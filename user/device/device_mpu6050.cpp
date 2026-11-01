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
static constexpr float RTA       = 57.324841f;

static constexpr uint32_t I2C_TIMEOUT_MS = 10U;


DeviceMpu6050::DeviceMpu6050(const Config &config)
  : _config(config), _data(), _gyro_offset{0.0f, 0.0f, 0.0f}, _g_norm(0.0f), _q{1.0f, 0.0f, 0.0f, 0.0f}, _yaw_last(0.0f),
    _yaw_round(0), _dwt_last(0U)
{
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


float DeviceMpu6050::dwt_delta_s(void)
{
  const uint32_t now = DWT->CYCCNT;
  const uint32_t d   = now - _dwt_last;
  _dwt_last          = now;
  return static_cast<float>(d) / static_cast<float>(SystemCoreClock);
}


Status DeviceMpu6050::init(void)
{
  if (_config.hi2c == nullptr)
  {
    return Status::BAD_ARG;
  }

  // DWT 周期计数器（原 DWT_Init）
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->LAR = 0xC5ACCE55U; // Cortex-M7 需要先解锁
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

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
  _dwt_last = DWT->CYCCNT;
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

  // 原 MPU6050_Read：只读 gyro Z，|原始值| < 30 视为 0
  uint8_t buf[2] = {0};
  (void)read(REG_GYRO_OUT + 4U, buf, 2U);
  const int16_t raw = static_cast<int16_t>((buf[0] << 8) | buf[1]);
  d.gyro[0]         = 0.0f;
  d.gyro[1]         = 0.0f;
  d.gyro[2]         = raw * GYRO_SEN - _gyro_offset[2];
  if (fabsf(d.gyro[2] / GYRO_SEN) < 30.0f)
  {
    d.gyro[2] = 0.0f;
  }

  // 原 IMUupdate：只用 gyro Z 积分四元数
  const float dt  = dwt_delta_s();
  const float gz  = d.gyro[2];
  const float tq0 = _q[0] + (-_q[3] * gz) * dt * 0.5f;
  const float tq1 = _q[1] + (_q[2] * gz) * dt * 0.5f;
  const float tq2 = _q[2] + (-_q[1] * gz) * dt * 0.5f;
  const float tq3 = _q[3] + (_q[0] * gz) * dt * 0.5f;
  const float norm = inv_sqrt(tq0 * tq0 + tq1 * tq1 + tq2 * tq2 + tq3 * tq3);
  _q[0]            = tq0 * norm;
  _q[1]            = tq1 * norm;
  _q[2]            = tq2 * norm;
  _q[3]            = tq3 * norm;

  d.yaw   = -atan2f(2 * _q[1] * _q[2] + 2 * _q[0] * _q[3], -2 * _q[2] * _q[2] - 2 * _q[3] * _q[3] + 1) * RTA;
  d.roll  = -asinf(-2 * _q[1] * _q[3] + 2 * _q[0] * _q[2]) * RTA;
  d.pitch = -atan2f(2 * _q[2] * _q[3] + 2 * _q[0] * _q[1], -2 * _q[1] * _q[1] - 2 * _q[2] * _q[2] + 1) * RTA;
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
