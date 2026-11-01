#include "brain.hpp"

#include "frame_sync.hpp"
#include "holder.hpp"
#include "robot_check.hpp"

#include "FreeRTOS.h" // IWYU pragma: keep
#include "queue.h"

#include <string.h>


static constexpr size_t VISION_RX_LEN = 29U;
static constexpr size_t VISION_TX_LEN = 31U;
static constexpr size_t LIDAR_RX_LEN  = 10U; // 原工程按 IDLE 分帧、只读到下标 9；这里按最短 10 字节切帧，多出的字节在找帧头时跳过
static constexpr size_t LIDAR_TX_LEN  = 10U;

static const uint8_t VISION_HEADER[2] = {'V', 'G'};
static const uint8_t LIDAR_HEADER[1]  = {0xAA};

static FrameSync<VISION_RX_LEN, 2> vision_sync(VISION_HEADER);
static FrameSync<LIDAR_RX_LEN, 1>  lidar_sync(LIDAR_HEADER);

static QueueHandle_t vision_queue = nullptr;
static QueueHandle_t lidar_queue  = nullptr;


Status brain_init(void)
{
  vision_queue = xQueueCreate(8, VISION_RX_LEN);
  lidar_queue  = xQueueCreate(4, LIDAR_RX_LEN);
  return (vision_queue != nullptr && lidar_queue != nullptr) ? Status::OK : Status::FULL;
}


/* ==================== 接收（uart_rx_task） ==================== */

void brain_vision_feed(const uint8_t *data, size_t len)
{
  if (len > 0U)
  {
    vision_online.refresh_task(); // 原工程：每次 IDLE 中断都清零视觉离线计数，不看内容
  }
  for (size_t i = 0; i < len; ++i)
  {
    if (vision_sync.push(data[i]))
    {
      const uint8_t *f = vision_sync.frame();
      if (f[27] == 'E' && f[28] == 'N')
      {
        (void)xQueueSend(vision_queue, f, 0);
      }
    }
  }
}


void brain_lidar_feed(const uint8_t *data, size_t len)
{
  if (len > 0U)
  {
    lidar_online.refresh_task();
  }
  for (size_t i = 0; i < len; ++i)
  {
    if (lidar_sync.push(data[i]))
    {
      (void)xQueueSend(lidar_queue, lidar_sync.frame(), 0);
    }
  }
}


/* ==================== 解包（控制任务） ==================== */

/** @brief 原 Brain_Autoaim_DataUnpack（AUTOAIM_VERSION == 2） */
static void apply_vision(Brain &brain, Holder &holder, const Et08Data &rc, const Referee &referee, const uint8_t *buf)
{
  BrainAutoaim &a = brain.autoaim;

  // TODO(原工程bug)：用带符号的速度环误差判断"可以开火"，误差为负时永远满足；照搬
  a.is_fire = (buf[2] == 2 && (holder.yaw_s.pid.core.error() < 0.5f && holder.pitch.pid.core.error() < 0.4f)) ? 1 : 0;

  if (buf[2] != 0)
  {
    a.mode = AimState::LOCK;
    memcpy(&a.yaw, buf + 3, 4);
    a.yaw *= 180 / 3.1415f;
    memcpy(&a.yaw_vel, buf + 7, 4);
    a.yaw_vel *= 180 / 3.1415f;
    memcpy(&a.yaw_acc, buf + 11, 4);
    a.yaw_acc *= 180 / 3.1415f;
    memcpy(&a.pitch, buf + 15, 4);
    a.pitch *= -180 / 3.1415f;
    memcpy(&a.pitch_vel, buf + 19, 4);
    a.pitch_vel *= 180 / 3.1415f;
    memcpy(&a.pitch_acc, buf + 23, 4);
    a.pitch_acc *= 180 / 3.1415f;
    a.dislock_cnt = 3;
  }
  else if (a.mode == AimState::LOCK && a.dislock_cnt > 0)
  {
    a.dislock_cnt--;
  }
  else
  {
    a.mode = AimState::CRUISE;
  }

  if ((rc.s2 == 2 || referee.game_prograss == 4) && a.mode != AimState::CRUISE)
  {
    holder.yaw_s.target_angle = a.yaw;
    holder.pitch.target_angle = a.pitch;
  }
}


/** @brief 原 Brain_Lidar_DataUnpack */
static void apply_lidar(Brain &brain, const uint8_t *buf)
{
  BrainLidar &l = brain.lidar;
  l.frame_type  = buf[1];
  l.movemode    = buf[2];
  if (l.frame_type == 1) // BRAIN_TO_ROBOT_CMD
  {
    l.vx     = (((buf[3] & 0x40) == 0) ? 1.0f : -1.0f) * ((static_cast<float>((buf[3] & 0x3F) * 100 + buf[4]) / 100.0f));
    l.vy     = ((buf[5] & 0x40) ? -1.0f : 1.0f) * (static_cast<float>((buf[5] & 0x3f) * 100 + buf[6]) / 100.0f);
    l.stance = buf[9];
  }
}


void brain_apply_pending(Brain &brain, Holder &holder, const Et08Data &rc, const Referee &referee)
{
  uint8_t frame[VISION_RX_LEN];
  while (xQueueReceive(vision_queue, frame, 0) == pdTRUE)
  {
    apply_vision(brain, holder, rc, referee, frame);
  }
  while (xQueueReceive(lidar_queue, frame, 0) == pdTRUE)
  {
    apply_lidar(brain, frame);
  }
}


/* ==================== 发送（控制任务） ==================== */

/** @brief 整帧放得下才发，避免非阻塞发送只写进半帧 */
static void send_frame(BspUart<128> &uart, const uint8_t *buf, size_t len)
{
  if (uart.get_tx_free_space() >= len)
  {
    (void)uart.send(buf, len, 0U);
  }
}


void brain_send_autoaim(BspUart<128> &uart, const Brain &brain, const DmImuData &imu)
{
  uint8_t buf[VISION_TX_LEN] = {0};
  buf[0]                     = 'G';
  buf[1]                     = 'V';
  buf[2]                     = brain.autoaim.Mode;
  // TODO(原工程bug)：DM IMU 的 gyro 已经是 rad/s，这里又按"度 → 弧度"乘了一次 π/180（且用 3.14 近似 π）；照搬
  const float temp_yaw         = imu.yaw / 180.0f * 3.14f;
  const float temp_yaw_gyro    = imu.gyro[2] / 180 * 3.14f;
  const float temp_roll        = imu.roll / 180 * 3.14f;
  const float temp_pitch       = imu.pitch / 180 * 3.14f;
  const float temp_pitch_gyro  = imu.gyro[1] / 180 * 3.14f;
  const float temp_v           = 22.0f;
  memcpy(buf + 3, &temp_yaw, 4);
  memcpy(buf + 7, &temp_yaw_gyro, 4);
  memcpy(buf + 11, &temp_pitch, 4);
  memcpy(buf + 15, &temp_pitch_gyro, 4);
  memcpy(buf + 19, &temp_roll, 4);
  memcpy(buf + 23, &temp_v, 4);
  // buf[27]、buf[28] 原工程未赋值（静态缓冲恒为 0）
  buf[29] = 'E';
  buf[30] = 'N';
  send_frame(uart, buf, sizeof(buf));
}


void brain_send_lidar(BspUart<128> &uart, const Referee &referee)
{
  uint8_t buf[LIDAR_TX_LEN];
  buf[0] = 0xBB;
  buf[1] = static_cast<uint8_t>(referee.game_time & 0xFF);
  buf[2] = static_cast<uint8_t>(referee.game_time >> 8);
  buf[3] = static_cast<uint8_t>(referee.robot_HP & 0xFF);
  buf[4] = static_cast<uint8_t>(referee.robot_HP >> 8);
  buf[5] = referee.base_flag;
  buf[6] = (referee.shoot_num <= 50) ? 0x01 : 0x00;
  buf[7] = referee.lidar_target_state;
  buf[8] = referee.outpost_flag;
  buf[9] = 0xFF;
  send_frame(uart, buf, sizeof(buf));
}
