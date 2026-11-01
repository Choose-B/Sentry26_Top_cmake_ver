/**
 * @file interboard.hpp
 * @brief 上下板通信（CAN2，标准帧 8 字节），协议与原工程 interboard.c 逐位一致
 *
 * @details Top → Base（每 4 ms 轮流发一帧，同一 ID 12 ms 一次，与原工程真实速率一致）：
 *            0x101 遥控 + 状态位，0x102 MPU6050 大 yaw 角度 / 角速度，0x103 雷达速度
 *          Base → Top：0x105 / 0x106 裁判系统数据（CanRxNode 在 can_rx 任务里解包）
 */

#ifndef __INTERBOARD_HPP__
#define __INTERBOARD_HPP__

#include "bsp_can.hpp"
#include "device_et08.hpp"
#include "status.hpp"

#include <stdint.h>

/** @brief 下板转发的裁判系统数据（字段与原 Top.Referee 一致） */
struct Referee
{
  uint8_t  game_prograss;
  uint16_t cooling_limit;
  uint16_t cooling_heat;
  uint8_t  shooter_output;
  uint16_t robot_HP;
  uint16_t game_time;
  uint8_t  gimbal_output;
  uint8_t  robot_id;
  uint16_t shoot_num;
  uint8_t  lidar_target_state;
  uint8_t  small_buff;
  uint8_t  big_buff;
  uint8_t  posture;
  uint8_t  base_flag;
  uint8_t  outpost_flag;
};

/** @brief 发往下板所需的本拍数据 */
struct InterboardTx
{
  Et08Data rc;
  bool     rc_online;
  bool     lidar_online;
  uint8_t  lidar_movemode;
  uint8_t  lidar_stance;
  float    lidar_vx;
  float    lidar_vy;
  uint8_t  autoaim_all_sense;
  uint8_t  autoaim_mode;   ///< Cruise / Lock（原 Brain.Autoaim.mode）
  float    yaw_s_target;   ///< 小 yaw 目标角（度）
  float    mpu_yaw_total;  ///< MPU6050 多圈 yaw（度）
  float    mpu_gyro_z;     ///< MPU6050 gyro Z（rad/s）
};

/** @brief 注册 0x105 / 0x106 接收节点（system_start() 之前调用） */
Status interboard_init(BspCan &can);

/** @brief 发送下一帧（0x101 → 0x102 → 0x103 轮流；原 TopBoardDataTrans） */
void interboard_send_next(BspCan &can, const InterboardTx &tx);

/** @brief 读取裁判数据快照 */
Referee referee_snapshot(void);

#endif // __INTERBOARD_HPP__
