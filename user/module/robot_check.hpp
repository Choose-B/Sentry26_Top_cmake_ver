/**
 * @file robot_check.hpp
 * @brief 在线检测（原 check.c 的 RobotOnlineState）：接收机 / 视觉 / 雷达
 *
 * @details 原工程每拍把计数器加一、收到数据清零，超过 100 拍（200 ms）判离线。
 *          这里改用库的 Online（sys_task 每 1 ms 调 Online::update()），超时按真实时间取 200 ms。
 *          电机在线计数、FPS 统计原工程只做调试观察，不参与控制，未移植（DjiMotor / DeviceDmMotor 自带 online()）。
 */

#ifndef __ROBOT_CHECK_HPP__
#define __ROBOT_CHECK_HPP__

#include "device_et08.hpp"
#include "online_check.hpp"

extern Online vision_online; ///< 视觉串口：收到任何字节即刷新（原工程每次 IDLE 中断都清零计数）
extern Online lidar_online;  ///< 雷达串口：同上

/** @brief 一拍的在线状态（原 check_robot_state.Check_Usart + rc_Ctrl_et.isOnline） */
struct RobotCheck
{
  bool receiver;  ///< 接收机有数据
  bool rc_online; ///< 遥控"可控"：接收机在线且解锁（sA == 1）且 ch2 != 1
  bool vision;    ///< 视觉在线
  bool lidar;     ///< 雷达在线
};

/** @brief 计算本拍在线状态 */
RobotCheck robot_check_update(const DeviceEt08 &et08, const Et08Data &rc);

#endif // __ROBOT_CHECK_HPP__
