#include "interboard.hpp"

#include "can_rx_node.hpp"

#include "FreeRTOS.h" // IWYU pragma: keep
#include "task.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>


static Referee referee = {};


/* ==================== 接收（can_rx 任务） ==================== */

static Status on_0x105(void *context, const CanRxMsg &rx)
{
  (void)context;
  const uint8_t *d = rx.data;
  taskENTER_CRITICAL();
  referee.game_prograss  = d[0];
  referee.cooling_limit  = static_cast<uint16_t>(static_cast<uint16_t>(d[1]) | static_cast<uint16_t>(d[2] << 8));
  referee.cooling_heat   = static_cast<uint16_t>(static_cast<uint16_t>(d[3]) | static_cast<uint16_t>(d[4] << 8));
  referee.shooter_output = d[5];
  referee.robot_HP       = static_cast<uint16_t>(static_cast<uint16_t>(d[6]) | static_cast<uint16_t>(d[7] << 8));
  taskEXIT_CRITICAL();
  return Status::OK;
}


static Status on_0x106(void *context, const CanRxMsg &rx)
{
  (void)context;
  const uint8_t *d = rx.data;
  taskENTER_CRITICAL();
  referee.game_time          = static_cast<uint16_t>(static_cast<uint16_t>(d[0]) | static_cast<uint16_t>(d[1] << 8));
  referee.gimbal_output      = d[2];
  referee.robot_id           = d[3];
  referee.shoot_num          = static_cast<uint16_t>(static_cast<uint16_t>(d[4]) | static_cast<uint16_t>(d[5] << 8));
  referee.lidar_target_state = d[6] & 0x03;
  referee.small_buff         = (d[6] >> 2) & 0x03;
  referee.big_buff           = (d[6] >> 4) & 0x03;
  referee.posture            = (d[7] & 0x03);
  referee.base_flag          = ((d[7] >> 2) & 0x01);
  referee.outpost_flag       = ((d[7] >> 3) & 0x01);
  taskEXIT_CRITICAL();
  return Status::OK;
}


Status interboard_init(BspCan &can)
{
  if (regist(can, 0x105U, on_0x105) == nullptr)
  {
    return Status::FULL;
  }
  if (regist(can, 0x106U, on_0x106) == nullptr)
  {
    return Status::FULL;
  }
  return Status::OK;
}


Referee referee_snapshot(void)
{
  taskENTER_CRITICAL();
  const Referee copy = referee;
  taskEXIT_CRITICAL();
  return copy;
}


/* ==================== 发送（控制任务） ==================== */

/** @brief 原 pack_float_to_2bytes：×100 取整，符号位 0x40，高 6 位为百位、低字节为余数 */
static void pack_float_to_2bytes(uint8_t *buffer, int index, float val)
{
  int scaled = static_cast<int>(roundf(val * 100.0f));
  if (scaled > 6555)
  {
    scaled = 6555;
  }
  if (scaled < -6555)
  {
    scaled = -6555;
  }
  const uint8_t sign_bit   = (scaled < 0) ? 0x40 : 0x00;
  const int     abs_scaled = abs(scaled);
  int           high       = abs_scaled / 100;
  int           low        = abs_scaled % 100;
  if (high > 63)
  {
    low += (high - 63) * 100;
    high = 63;
  }
  buffer[index]     = static_cast<uint8_t>((high & 0x3F) | sign_bit);
  buffer[index + 1] = static_cast<uint8_t>(low & 0xFF);
}


static void send_remote(BspCan &can, const InterboardTx &tx)
{
  uint8_t yaw_turn = 0;
  if (tx.yaw_s_target > 30)
  {
    yaw_turn = 1;
  }
  else if (tx.yaw_s_target < -30)
  {
    yaw_turn = 2;
  }

  const Et08Data &rc = tx.rc;
  uint8_t         d[8];
  d[0] = static_cast<uint8_t>(rc.ch0 & 0xFF);
  d[1] = static_cast<uint8_t>((rc.ch0 >> 8) | ((rc.ch1 & 0x1F) << 3));
  d[2] = static_cast<uint8_t>((rc.ch1 >> 5) | ((rc.ch2 & 0x03) << 6));
  d[3] = static_cast<uint8_t>((rc.ch2 >> 2) & 0xFF);
  d[4] = static_cast<uint8_t>((rc.ch2 >> 10) | ((rc.ch3 & 0x7F) << 1));
  d[5] = static_cast<uint8_t>((rc.ch3 >> 7) | ((rc.s1 & 0x03) << 4) | ((rc.s2 & 0x03) << 6));
  d[6] = static_cast<uint8_t>(((tx.rc_online ? 1U : 0U) & 0x01) | (((tx.lidar_online ? 1U : 0U) & 0x01) << 1) |
                              ((tx.lidar_movemode & 0x03) << 2) | ((tx.autoaim_all_sense & 0x07) << 4) |
                              ((tx.autoaim_mode & 0x01) << 7));
  d[7] = static_cast<uint8_t>((yaw_turn & 0x03) | ((tx.lidar_stance & 0x07) << 2));
  (void)can.send(0x101U, d);
}


static void send_gyro(BspCan &can, const InterboardTx &tx)
{
  uint8_t d[8];
  memcpy(&d[0], &tx.mpu_yaw_total, sizeof(float));
  memcpy(&d[4], &tx.mpu_gyro_z, sizeof(float));
  (void)can.send(0x102U, d);
}


static void send_lidar(BspCan &can, const InterboardTx &tx)
{
  // TODO(原工程bug)：原代码把 Brain.Autoaim.Yaw 拷进了从不发送的 0x104 缓冲，0x103 的字节 4~7 恒为 0。照搬（不填）。
  uint8_t d[8] = {0};
  pack_float_to_2bytes(d, 0, tx.lidar_vx);
  pack_float_to_2bytes(d, 2, tx.lidar_vy);
  (void)can.send(0x103U, d);
}


void interboard_send_next(BspCan &can, const InterboardTx &tx)
{
  static uint8_t i = 0;
  if (i == 0)
  {
    send_remote(can, tx);
    i++;
  }
  else if (i == 1)
  {
    send_gyro(can, tx);
    i++;
  }
  else if (i == 2)
  {
    send_lidar(can, tx);
    i = 0;
  }
}
