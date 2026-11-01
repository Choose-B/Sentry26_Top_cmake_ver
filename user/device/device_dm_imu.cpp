#include "device_dm_imu.hpp"

#include "user_math.hpp"

#include "FreeRTOS.h" // IWYU pragma: keep
#include "task.h"

#include <math.h>
#include <string.h>


/* 数据量程——与原工程 DM_imu.h 一致 */
static constexpr float ACCEL_CAN_MAX = 235.2f, ACCEL_CAN_MIN = -235.2f;
static constexpr float GYRO_CAN_MAX = 34.88f, GYRO_CAN_MIN = -34.88f;
static constexpr float PITCH_CAN_MAX = 90.0f, PITCH_CAN_MIN = -90.0f;
static constexpr float ROLL_CAN_MAX = 180.0f, ROLL_CAN_MIN = -180.0f;
static constexpr float YAW_CAN_MAX = 180.0f, YAW_CAN_MIN = -180.0f;
static constexpr float QUAT_MIN = -1.0f, QUAT_MAX = 1.0f;

static constexpr uint8_t CMD_WRITE    = 1U;
static constexpr uint8_t COM_CAN      = 2U;
static constexpr uint8_t CAN_BAUD_1M  = 0U;


static inline uint32_t now_ms(void)
{
  return static_cast<uint32_t>(xTaskGetTickCount() * portTICK_PERIOD_MS);
}


DeviceDmImu::DeviceDmImu(BspCan &can, const Config &config)
  : _can(can), _config(config), _header{config.mst_id}, _sync(_header), _data(), _last_yaw(0.0f), _round(0.0f),
    _last_tick(0U), _init_flag(false)
{
}


void DeviceDmImu::write_reg(uint8_t reg_id, uint32_t data)
{
  uint8_t buf[8] = {0xCC, reg_id, CMD_WRITE, 0xDD, 0, 0, 0, 0};
  memcpy(buf + 4, &data, 4);
  (void)_can.send(_config.can_id, buf);
}


void DeviceDmImu::run(void)
{
  write_reg(CHANGE_COM, COM_CAN);
  write_reg(SET_BAUD, CAN_BAUD_1M);
  write_reg(SET_DELAY, 1000U);
  write_reg(CHANGE_ACTIVE, 1U);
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
  DmImuData d;
  taskENTER_CRITICAL();
  d = _data;
  taskEXIT_CRITICAL();

  switch (p[0])
  {
  case 1: // 加速度
  {
    const uint16_t a0 = static_cast<uint16_t>(p[3] << 8 | p[2]);
    const uint16_t a1 = static_cast<uint16_t>(p[5] << 8 | p[4]);
    const uint16_t a2 = static_cast<uint16_t>(p[7] << 8 | p[6]);
    d.accel[0]        = uint_to_float(a0, ACCEL_CAN_MIN, ACCEL_CAN_MAX, 16);
    d.accel[1]        = uint_to_float(a1, ACCEL_CAN_MIN, ACCEL_CAN_MAX, 16);
    d.accel[2]        = uint_to_float(a2, ACCEL_CAN_MIN, ACCEL_CAN_MAX, 16);
    break;
  }
  case 2: // 角速度
  {
    const uint16_t g0 = static_cast<uint16_t>(p[3] << 8 | p[2]);
    const uint16_t g1 = static_cast<uint16_t>(p[5] << 8 | p[4]);
    const uint16_t g2 = static_cast<uint16_t>(p[7] << 8 | p[6]);
    d.gyro[0]         = uint_to_float(g0, GYRO_CAN_MIN, GYRO_CAN_MAX, 16);
    d.gyro[1]         = uint_to_float(g1, GYRO_CAN_MIN, GYRO_CAN_MAX, 16);
    d.gyro[2]         = uint_to_float(g2, GYRO_CAN_MIN, GYRO_CAN_MAX, 16);
    break;
  }
  case 3: // 欧拉角
  {
    const int e0 = p[3] << 8 | p[2];
    const int e1 = p[5] << 8 | p[4];
    const int e2 = p[7] << 8 | p[6];
    d.pitch      = uint_to_float(e0, PITCH_CAN_MIN, PITCH_CAN_MAX, 16);
    d.yaw        = uint_to_float(e1, YAW_CAN_MIN, YAW_CAN_MAX, 16);
    d.roll       = uint_to_float(e2, ROLL_CAN_MIN, ROLL_CAN_MAX, 16);
    if (d.yaw - _last_yaw > 180.0f)
    {
      _round -= 1.0f;
    }
    if (d.yaw - _last_yaw < -180.0f)
    {
      _round += 1.0f;
    }
    _last_yaw         = d.yaw;
    d.yaw_total_angle = 360.0f * _round + d.yaw;
    break;
  }
  case 4: // 四元数
  {
    const int w = p[1] << 6 | ((p[2] & 0xF8) >> 2);
    const int x = (p[2] & 0x03) << 12 | (p[3] << 4) | ((p[4] & 0xF0) >> 4);
    const int y = (p[4] & 0x0F) << 10 | (p[5] << 2) | (p[6] & 0xC0) >> 6;
    const int z = (p[6] & 0x3F) << 8 | p[7];
    d.q[0]      = uint_to_float(w, QUAT_MIN, QUAT_MAX, 14);
    d.q[1]      = uint_to_float(x, QUAT_MIN, QUAT_MAX, 14);
    d.q[2]      = uint_to_float(y, QUAT_MIN, QUAT_MAX, 14);
    d.q[3]      = uint_to_float(z, QUAT_MIN, QUAT_MAX, 14);
    break;
  }
  default:
    return;
  }

  taskENTER_CRITICAL();
  _data = d;
  taskEXIT_CRITICAL();
  _last_tick = now_ms();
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
  // 原 DM_IMU_Calibration：静止 1 s → 发陀螺仪校准（IMU 会自动重启）→ 等数据刷新 → 1.5 s → 15 s 漂移检测；最多约 3 次
  // 原代码在主循环里忙等，这里改成每 1 ms 让出一次 CPU（数据由 uart_rx_task 刷新）
  _init_flag              = false;
  uint8_t     tried_cnt   = 0;
  const float still_gyro  = 0.02f;
  do
  {
    bool     moving     = false;
    uint32_t check_end  = now_ms() + 1000U;
    while (now_ms() < check_end)
    {
      const DmImuData d = snapshot();
      if (fabsf(d.gyro[0]) > still_gyro || fabsf(d.gyro[1]) > still_gyro || fabsf(d.gyro[2]) > still_gyro)
      {
        moving = true;
        break;
      }
      vTaskDelay(1);
    }

    if (!moving)
    {
      write_reg(GYRO_CALI, 0U);

      const DmImuData before = snapshot();
      // 等 IMU 重启后六个量全部刷新
      // 补充：原代码在这里无限等待；加 10 s 上限，超时按一次失败处理，避免 IMU 掉线时任务永远卡住
      const uint32_t wait_end = now_ms() + 10000U;
      bool           rebooted = false;
      while (now_ms() < wait_end)
      {
        const DmImuData d = snapshot();
        if (!(before.gyro[0] == d.gyro[0] || before.gyro[1] == d.gyro[1] || before.gyro[2] == d.gyro[2] ||
              before.pitch == d.pitch || before.yaw == d.yaw || before.roll == d.roll))
        {
          rebooted = true;
          break;
        }
        vTaskDelay(pdMS_TO_TICKS(10U));
      }

      if (rebooted)
      {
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
      }
      tried_cnt = static_cast<uint8_t>(tried_cnt + 10U);
    }

    tried_cnt++;
    vTaskDelay(pdMS_TO_TICKS(10U));
  } while (tried_cnt < 39U);
  return false;
}
