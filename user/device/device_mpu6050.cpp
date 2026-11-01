#include "device_mpu6050.hpp"

#ifdef HAL_I2C_MODULE_ENABLED

#include "user_math.hpp"

#include "FreeRTOS.h" // IWYU pragma: keep
#include "task.h"

#include <math.h>


/* 与原工程 mpu6050.h 一致 */
static constexpr float MPU6050_GX_OFFSET = -0.0100490293f;
static constexpr float MPU6050_GY_OFFSET = -0.00745377829f;
static constexpr float MPU6050_GZ_OFFSET = 0.0170729998f;
static constexpr float MPU6050_G_NORM    = 9.27340317f;

static constexpr uint8_t REG_WHO_AM_I = 0x75;
static constexpr uint8_t REG_ACC_OUT  = 0x3B;
static constexpr uint8_t REG_GYRO_OUT = 0x43;

static constexpr float ACCEL_SEN = 0.0011958740234375f;                 // ±4 g
static constexpr float GYRO_SEN  = 0.00053263221801584764920766930190693f; // ±1000 dps → rad/s
// TODO(原工程bug)：180/π = 57.2958，原工程写成 57.324841（角度整体偏大约 0.05%）；照搬
static constexpr float RTA       = 57.324841f;

static constexpr uint16_t BURST_LEN = 14U; // ACCEL_XOUT_H(0x3B) .. GYRO_ZOUT_L(0x48)，中间 2 字节是温度

static constexpr uint32_t I2C_TIMEOUT_MS = 10U;


DeviceMpu6050::DeviceMpu6050(const Config &config)
  : _config(config), _data(), _gyro_offset{0.0f, 0.0f, 0.0f}, _g_norm(0.0f), _last_gyr{0.0, 0.0, 0.0},
    _last_acc{0.0, 0.0, 0.0}, _yaw_last(0.0f), _yaw_round(0), _read_err_cnt(0U),
    _vqf(static_cast<vqf_real_t>(config.sample_period_s))
{
  _data.q[0] = 1.0f;
}


/*
 * 原 Sensors_I2C_WriteRegister / ReadRegister：失败时 DeInit + Init 复位总线，然后自旋等 IsDeviceReady。
 * 补充：原代码的 while (IsDeviceReady == TIMEOUT) 在器件掉线时会永远卡死（原来卡在中断里，整板停摆），
 *       这里只等一次，失败就返回错误，不影响其他任务。
 */
Status DeviceMpu6050::write_byte(uint8_t reg, uint8_t value)
{
  const HAL_StatusTypeDef st =
    HAL_I2C_Mem_Write(_config.hi2c, _config.address, reg, I2C_MEMADD_SIZE_8BIT, &value, 1U, I2C_TIMEOUT_MS);
  if (st != HAL_OK)
  {
    HAL_I2C_DeInit(_config.hi2c);
    HAL_I2C_Init(_config.hi2c);
    return Status::IO_ERROR;
  }
  (void)HAL_I2C_IsDeviceReady(_config.hi2c, _config.address, 1U, I2C_TIMEOUT_MS);
  return Status::OK;
}


Status DeviceMpu6050::read(uint8_t reg, uint8_t *data, uint16_t len)
{
  const HAL_StatusTypeDef st =
    HAL_I2C_Mem_Read(_config.hi2c, _config.address, reg, I2C_MEMADD_SIZE_8BIT, data, len, I2C_TIMEOUT_MS);
  if (st != HAL_OK)
  {
    HAL_I2C_DeInit(_config.hi2c);
    HAL_I2C_Init(_config.hi2c);
    return Status::IO_ERROR;
  }
  return Status::OK;
}


Status DeviceMpu6050::init(void)
{
  if (_config.hi2c == nullptr)
  {
    return Status::BAD_ARG;
  }

  (void)write_byte(0x6B, 0x01); // 休眠
  vTaskDelay(pdMS_TO_TICKS(500U));
  (void)write_byte(0x6B, 0x00); // 唤醒
  vTaskDelay(pdMS_TO_TICKS(50U));

  uint8_t who = 0U;
  (void)read(REG_WHO_AM_I, &who, 1U);
  if (who != 0x68U)
  {
    return Status::NOT_SUPPORTED;
  }

  (void)write_byte(0x6B, 0x00);
  vTaskDelay(pdMS_TO_TICKS(50U));
  (void)write_byte(0x19, 0x00); // 采样 1 kHz
  vTaskDelay(pdMS_TO_TICKS(50U));
  (void)write_byte(0x1A, 0x03); // DLPF
  vTaskDelay(pdMS_TO_TICKS(50U));
  (void)write_byte(0x1B, 0x10); // ±1000 dps
  vTaskDelay(pdMS_TO_TICKS(50U));
  (void)write_byte(0x1C, 0x09); // ±4 g
  vTaskDelay(pdMS_TO_TICKS(50U));

  calibrate_offset();
  _vqf.resetState(); // 标定期间没有喂数据，从这里开始积分
  return Status::OK;
}


void DeviceMpu6050::calibrate_offset(void)
{
  // 原 MPU6050_Calibrate_Offset：1000 次平均，超 12 s 用出厂默认值
  const uint16_t   cali_times = 1000U;
  const TickType_t start      = xTaskGetTickCount();
  uint8_t          acc_buf[6] = {0};
  uint8_t          gyro_buf[6] = {0};
  float            accel[3];
  float            gyro[3];

  do
  {
    if ((xTaskGetTickCount() - start) > pdMS_TO_TICKS(12000U))
    {
      _gyro_offset[0] = MPU6050_GX_OFFSET;
      _gyro_offset[1] = MPU6050_GY_OFFSET;
      _gyro_offset[2] = MPU6050_GZ_OFFSET;
      _g_norm         = MPU6050_G_NORM;
      break;
    }
    vTaskDelay(pdMS_TO_TICKS(5U));
    _g_norm         = 0.0f;
    _gyro_offset[0] = 0.0f;
    _gyro_offset[1] = 0.0f;
    _gyro_offset[2] = 0.0f;
    for (uint16_t i = 0; i < cali_times; ++i)
    {
      (void)read(REG_ACC_OUT, acc_buf, 6U);
      accel[0] = static_cast<int16_t>((acc_buf[0] << 8) | acc_buf[1]) * ACCEL_SEN;
      accel[1] = static_cast<int16_t>((acc_buf[2] << 8) | acc_buf[3]) * ACCEL_SEN;
      accel[2] = static_cast<int16_t>((acc_buf[4] << 8) | acc_buf[5]) * ACCEL_SEN;
      _g_norm += sqrtf(accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2]);

      (void)read(REG_GYRO_OUT, gyro_buf, 6U);
      gyro[0] = static_cast<int16_t>((gyro_buf[0] << 8) | gyro_buf[1]) * GYRO_SEN;
      gyro[1] = static_cast<int16_t>((gyro_buf[2] << 8) | gyro_buf[3]) * GYRO_SEN;
      gyro[2] = static_cast<int16_t>((gyro_buf[4] << 8) | gyro_buf[5]) * GYRO_SEN;
      _gyro_offset[0] += gyro[0];
      _gyro_offset[1] += gyro[1];
      _gyro_offset[2] += gyro[2];
      vTaskDelay(1); // 原 DWT_Delay_s(0.0005)
    }
    _g_norm /= static_cast<float>(cali_times);
    for (uint8_t i = 0; i < 3; ++i)
    {
      _gyro_offset[i] /= static_cast<float>(cali_times);
    }
  } while (fabsf(_g_norm - 9.8f) > 6.0f || fabsf(_gyro_offset[0]) > 1.0f || fabsf(_gyro_offset[2]) > 0.08f);
}


void DeviceMpu6050::update(void)
{
  Mpu6050Data d;
  taskENTER_CRITICAL();
  d = _data;
  taskEXIT_CRITICAL();

  // 连读加速度 + 温度 + 角速度；读失败时沿用上一帧，保证 VQF 每个周期都积分一次
  uint8_t buf[BURST_LEN] = {0};
  if (read(REG_ACC_OUT, buf, BURST_LEN) == Status::OK)
  {
    for (uint8_t i = 0; i < 3; ++i)
    {
      const int16_t acc_raw  = static_cast<int16_t>((buf[2 * i] << 8) | buf[2 * i + 1]);
      const int16_t gyro_raw = static_cast<int16_t>((buf[8 + 2 * i] << 8) | buf[8 + 2 * i + 1]);
      _last_acc[i]           = static_cast<vqf_real_t>(acc_raw * ACCEL_SEN);
      _last_gyr[i]           = static_cast<vqf_real_t>(gyro_raw * GYRO_SEN - _gyro_offset[i]);
    }
  }
  else
  {
    _read_err_cnt = _read_err_cnt + 1U;
  }

  // 对外角速度：原 MPU6050_Read 的处理（减零偏，|原始值| < 30 视为 0）
  for (uint8_t i = 0; i < 3; ++i)
  {
    d.accel[i] = static_cast<float>(_last_acc[i]);
    d.gyro[i]  = static_cast<float>(_last_gyr[i]);
    if (fabsf(d.gyro[i] / GYRO_SEN) < 30.0f)
    {
      d.gyro[i] = 0.0f;
    }
  }

  // VQF 六轴姿态（替代原 IMUupdate 的单轴积分）；全零加速度（还没读到过数据）VQF 自己会跳过
  _vqf.update(_last_gyr, _last_acc);
  vqf_real_t quat[4];
  _vqf.getQuat6D(quat);
  const float q0 = static_cast<float>(quat[0]);
  const float q1 = static_cast<float>(quat[1]);
  const float q2 = static_cast<float>(quat[2]);
  const float q3 = static_cast<float>(quat[3]);
  d.q[0]         = q0;
  d.q[1]         = q1;
  d.q[2]         = q2;
  d.q[3]         = q3;

  // 欧拉角：原 IMUupdate 的公式与符号（yaw 取反；"roll" / "pitch" 的命名也照搬）
  d.yaw   = -atan2f(2 * q1 * q2 + 2 * q0 * q3, -2 * q2 * q2 - 2 * q3 * q3 + 1) * RTA;
  d.roll  = -asinf(float_constrain(-2 * q1 * q3 + 2 * q0 * q2, -1.0f, 1.0f)) * RTA;
  d.pitch = -atan2f(2 * q2 * q3 + 2 * q0 * q1, -2 * q1 * q1 - 2 * q2 * q2 + 1) * RTA;
  if (d.yaw - _yaw_last > 180.0f)
  {
    _yaw_round--;
  }
  else if (d.yaw - _yaw_last < -180.0f)
  {
    _yaw_round++;
  }
  d.yaw_total_angle = 360.0f * _yaw_round + d.yaw;
  _yaw_last         = d.yaw;

  taskENTER_CRITICAL();
  _data = d;
  taskEXIT_CRITICAL();
}


Mpu6050Data DeviceMpu6050::snapshot(void) const
{
  taskENTER_CRITICAL();
  const Mpu6050Data copy = _data;
  taskEXIT_CRITICAL();
  return copy;
}

#endif // HAL_I2C_MODULE_ENABLED
