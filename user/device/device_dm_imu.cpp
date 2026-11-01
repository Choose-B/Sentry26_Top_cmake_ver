#include "device_dm_imu.hpp"

#include "quaternion.hpp"
#include "user_math.hpp"

#include "FreeRTOS.h" // IWYU pragma: keep
#include "task.h"

#include <math.h>
#include <string.h>


/* 数据量程——与原工程 DM_imu.h 一致（IMU 自带的欧拉角 / 四元数不再使用） */
static constexpr float ACCEL_CAN_MAX = 235.2f, ACCEL_CAN_MIN = -235.2f;
static constexpr float GYRO_CAN_MAX = 34.88f, GYRO_CAN_MIN = -34.88f;

static constexpr double RAD_TO_DEG = 180.0 / PI_D;

static constexpr uint8_t CMD_WRITE = 1U;

/** 加速度模长平方的下限（m²/s⁴）：IMU 冷启动异常时发全 0 帧，模长约 0.006；静止时约 9.8，取 1 m/s² 区分 */
static constexpr float ACCEL_VALID_MIN_SQ = 1.0f;


static inline uint32_t now_ms(void)
{
  return static_cast<uint32_t>(xTaskGetTickCount() * portTICK_PERIOD_MS);
}


DeviceDmImu::DeviceDmImu(BspUart<128> &uart, const Config &config)
  : _uart(uart), _config(config), _header{config.mst_id}, _sync(_header), _data(), _has_acc(false), _has_gyro(false),
    _acc_tick(0U), _gyro_tick(0U), _pkt_cnt{0U, 0U, 0U, 0U, 0U}, _att_source(AttitudeSource::NONE), _last_yaw(0.0f), _round(0.0f), _last_tick(0U), _init_flag(false), _reset_request(false),
    _vqf(static_cast<vqf_real_t>(config.sample_period_s))
{
  _data.q[0] = 1.0f;
}


/** @brief 加速度是否像真实数据（float / vqf_real_t 都用） */
template <typename T>
static bool accel_valid(const T acc[3])
{
  return acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2] > static_cast<T>(ACCEL_VALID_MIN_SQ);
}


bool DeviceDmImu::write_reg(uint8_t reg_id, uint32_t data)
{
  // [目标 CAN ID][8 字节 CAN 载荷]：转换板校验 0xCC / 0xDD 后转成 CAN 标准帧发给 IMU。
  // 超时 0：在 update()（1 kHz 姿态循环）里调用，不能等；发不出去由调用方下个周期重试
  const uint8_t buf[PACKET_LEN] = {_config.can_id, 0xCCU, reg_id, CMD_WRITE, 0xDDU, static_cast<uint8_t>(data),
                                   static_cast<uint8_t>(data >> 8), static_cast<uint8_t>(data >> 16),
                                   static_cast<uint8_t>(data >> 24)};
  return _uart.send(buf, sizeof(buf), 0U) == Status::OK;
}


void DeviceDmImu::revive_poll(uint32_t now, bool acc_fresh, bool acc_ok)
{
  if (!acc_fresh || acc_ok)
  {
    _zero_since = 0U; // 没收到加速度包（不是这个问题）或数据正常
    return;
  }
  if (_zero_since == 0U)
  {
    _zero_since = (now == 0U) ? 1U : now; // 0 留作"不在全 0 状态"
    return;
  }
  if ((now - _zero_since) < REVIVE_ZERO_MS)
  {
    return;
  }
  if (_reboot_cnt != 0U && (now - _last_reboot) < REVIVE_HOLDOFF_MS)
  {
    return;
  }
  if (write_reg(REBOOT_IMU, 0U))
  {
    _reboot_cnt  = _reboot_cnt + 1U;
    _last_reboot = now;
    _zero_since  = now; // 重启后要重新攒满 REVIVE_ZERO_MS 才再判断
  }
}


void DeviceDmImu::feed(const uint8_t *data, size_t len)
{
  for (size_t i = 0; i < len; ++i)
  {
    if (_sync.push(data[i]))
    {
      handle_packet(_sync.frame() + 1);
    }
  }
}


void DeviceDmImu::handle_packet(const uint8_t *p)
{
  // 三轴同在一个包里，解码后在临界区里只改对应的三个量，不碰 update() 写的姿态字段
  const uint32_t now = now_ms();
  switch (p[0])
  {
  case 1: // 加速度
  {
    const uint16_t a0 = static_cast<uint16_t>(p[3] << 8 | p[2]);
    const uint16_t a1 = static_cast<uint16_t>(p[5] << 8 | p[4]);
    const uint16_t a2 = static_cast<uint16_t>(p[7] << 8 | p[6]);
    const float    ax = uint_to_float(a0, ACCEL_CAN_MIN, ACCEL_CAN_MAX, 16);
    const float    ay = uint_to_float(a1, ACCEL_CAN_MIN, ACCEL_CAN_MAX, 16);
    const float    az = uint_to_float(a2, ACCEL_CAN_MIN, ACCEL_CAN_MAX, 16);
    taskENTER_CRITICAL();
    _data.accel[0] = ax;
    _data.accel[1] = ay;
    _data.accel[2] = az;
    _has_acc       = true;
    _acc_tick      = now;
    taskEXIT_CRITICAL();
    break;
  }
  case 2: // 角速度
  {
    const uint16_t g0 = static_cast<uint16_t>(p[3] << 8 | p[2]);
    const uint16_t g1 = static_cast<uint16_t>(p[5] << 8 | p[4]);
    const uint16_t g2 = static_cast<uint16_t>(p[7] << 8 | p[6]);
    const float    gx = uint_to_float(g0, GYRO_CAN_MIN, GYRO_CAN_MAX, 16);
    const float    gy = uint_to_float(g1, GYRO_CAN_MIN, GYRO_CAN_MAX, 16);
    const float    gz = uint_to_float(g2, GYRO_CAN_MIN, GYRO_CAN_MAX, 16);
    taskENTER_CRITICAL();
    _data.gyro[0] = gx;
    _data.gyro[1] = gy;
    _data.gyro[2] = gz;
    _has_gyro     = true;
    _gyro_tick    = now;
    taskEXIT_CRITICAL();
    break;
  }
  case 3: // IMU 自己解算的欧拉角：不可信，丢弃
  case 4: // IMU 自己解算的四元数：不可信，丢弃
    break;
  default: // IMU 对命令的应答等：留一份给调试器看
    memcpy(_last_unknown, p, sizeof(_last_unknown));
    _last_unknown_tick = now;
    _pkt_cnt[0]        = _pkt_cnt[0] + 1U;
    return;
  }
  _pkt_cnt[p[0]] = _pkt_cnt[p[0]] + 1U;
  _last_tick     = now;
}


void DeviceDmImu::update(void)
{
  if (_reset_request)
  {
    _reset_request = false;
    _vqf.resetState();
  }

  vqf_real_t gyr[3];
  vqf_real_t acc[3];
  bool       has_gyro;
  bool       has_acc;
  uint32_t   gyro_tick;
  uint32_t   acc_tick;
  taskENTER_CRITICAL();
  for (int i = 0; i < 3; ++i)
  {
    gyr[i] = static_cast<vqf_real_t>(_data.gyro[i]);
    acc[i] = static_cast<vqf_real_t>(_data.accel[i]);
  }
  has_gyro  = _has_gyro;
  has_acc   = _has_acc;
  gyro_tick = _gyro_tick;
  acc_tick  = _acc_tick;
  taskEXIT_CRITICAL();

  const uint32_t now       = now_ms();
  const bool     acc_fresh = has_acc && (now - acc_tick) <= STALE_MS;
  const bool     acc_ok    = accel_valid(acc);
  revive_poll(now, acc_fresh, acc_ok);

  if (!has_gyro || (now - gyro_tick) > STALE_MS)
  {
    _att_source = AttitudeSource::NONE; // 没有角速度 / 角速度断了：姿态保持
    return;
  }

  // 加速度缺失时只做陀螺仪积分（VQF::update(gyr, acc) 本身就是 updateGyr + updateAcc）
  _vqf.updateGyr(gyr);
  // 全 0 的加速度帧（IMU 冷启动异常，见文件头）不能送进 VQF：它会把量化误差 (-1,-1,-1) 方向当成重力，
  // 解出 pitch 35.26° / roll -135° 的假姿态
  if (acc_fresh && acc_ok)
  {
    _vqf.updateAcc(acc);
    _att_source = AttitudeSource::SIX_AXIS;
  }
  else
  {
    _att_source = AttitudeSource::GYRO_ONLY;
  }
  vqf_real_t quat[4];
  _vqf.getQuat6D(quat);

  double q[4];
  for (int i = 0; i < 4; ++i)
  {
    q[i] = static_cast<double>(quat[i]);
  }
  double yaw_rad   = 0.0;
  double pitch_rad = 0.0;
  double roll_rad  = 0.0;
  Quaternion::from_array(q).to_euler_zyx(yaw_rad, pitch_rad, roll_rad);
  const float yaw   = static_cast<float>(yaw_rad * RAD_TO_DEG);
  const float pitch = static_cast<float>(pitch_rad * RAD_TO_DEG);
  const float roll  = static_cast<float>(roll_rad * RAD_TO_DEG);

  // 多圈 yaw（与原工程对 IMU yaw 的处理一致）
  if (yaw - _last_yaw > 180.0f)
  {
    _round -= 1.0f;
  }
  if (yaw - _last_yaw < -180.0f)
  {
    _round += 1.0f;
  }
  _last_yaw            = yaw;
  const float yaw_total = 360.0f * _round + yaw;

  taskENTER_CRITICAL();
  _data.yaw             = yaw;
  _data.pitch           = pitch;
  _data.roll            = roll;
  _data.yaw_total_angle = yaw_total;
  for (int i = 0; i < 4; ++i)
  {
    _data.q[i] = static_cast<float>(q[i]);
  }
  taskEXIT_CRITICAL();
}


DmImuData DeviceDmImu::snapshot(void) const
{
  taskENTER_CRITICAL();
  const DmImuData copy = _data;
  taskEXIT_CRITICAL();
  return copy;
}


bool DeviceDmImu::calibrate(void)
{
  // 原 DM_IMU_Calibration：静止 1 s → 发 GYRO_CALI（IMU 校准后自动重启）→ 等数据刷新 → 1.5 s → 15 s 漂移检测；最多约 3 次。
  // IMU 固件 2.0.x 的零偏校准结果保存在 IMU 里，在达妙上位机里做一次即可（见文件头），这里不再发 GYRO_CALI，
  // 只保留检查部分。数据由 uart_rx_task 刷新，每 1 ms 让出一次 CPU
  _init_flag = false;

  // 等 IMU 输出有效数据：冷启动全 0 时 update() 约 0.5 s 后发重启，不行每 3 s 再发（见文件头），这里最多等 10 s
  const uint32_t valid_end = now_ms() + 10000U;
  while (!accel_valid(snapshot().accel))
  {
    if (now_ms() >= valid_end)
    {
      return false;
    }
    vTaskDelay(pdMS_TO_TICKS(10U));
  }

  uint8_t     tried_cnt  = 0;
  const float still_gyro = 0.02f;
  do
  {
    bool     moving    = false;
    uint32_t check_end = now_ms() + 1000U;
    while (now_ms() < check_end)
    {
      const DmImuData d = snapshot();
      if (!accel_valid(d.accel) || fabsf(d.gyro[0]) > still_gyro || fabsf(d.gyro[1]) > still_gyro || fabsf(d.gyro[2]) > still_gyro)
      {
        moving = true;
        break;
      }
      vTaskDelay(1);
    }

    if (!moving)
    {
      // 静止：VQF 从头积分（yaw 归零、零偏估计重来），收敛 1.5 s 后看 15 s 内 yaw 漂移
      request_attitude_reset();
      vTaskDelay(pdMS_TO_TICKS(1500U));

      const float    yaw0       = snapshot().yaw;
      float          yaw_p_err  = 0.0f;
      float          yaw_n_err  = 0.0f;
      const uint32_t delta_time = 15000U;
      check_end                 = now_ms() + delta_time;
      while (now_ms() < check_end)
      {
        float yaw_err = snapshot().yaw - yaw0;
        if (yaw_err > 180.0f)
        {
          yaw_err -= 360.0f;
        }
        if (yaw_err < -180.0f)
        {
          yaw_err += 360.0f;
        }
        if (yaw_err > yaw_p_err)
        {
          yaw_p_err = yaw_err;
        }
        if (yaw_err < yaw_n_err)
        {
          yaw_n_err = yaw_err;
        }
        vTaskDelay(1);
      }
      const float max_err = (yaw_p_err > -yaw_n_err) ? yaw_p_err : -yaw_n_err;
      if (max_err < static_cast<float>(delta_time) * (6.0f / 7 / 60 / 1000))
      {
        _init_flag = true;
        return true;
      }
      tried_cnt = static_cast<uint8_t>(tried_cnt + 10U);
    }

    tried_cnt++;
    vTaskDelay(pdMS_TO_TICKS(10U));
  } while (tried_cnt < 39U);
  return false;
}
