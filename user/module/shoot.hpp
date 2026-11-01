/**
 * @file shoot.hpp
 * @brief 拨盘（M2006）发射控制，移植自原工程 shoot.c（SHOOT_PLANT_VERSON == 1）
 *
 * @details 热量门限 → 射击分频 → 每发拨盘目标 +36°（打符低 pitch 时 +18°）→ 单速度环（8000 rpm / 0）→ 堵转反转。
 *          摩擦轮控制原工程没有调用（FrictionWheelControl 被注释），这里也不实现，摩擦轮恒发 0。
 *          所有"拍数"常量按 ORIGIN_TICKS() 换算，保持与原车真实时间一致。
 */

#ifndef __SHOOT_HPP__
#define __SHOOT_HPP__

#include "cubot_pid.hpp"
#include "device_et08.hpp"
#include "interboard.hpp"

#include <stdint.h>

/** @brief 本拍发射控制输入 */
struct ShootInput
{
  Et08Data rc;
  bool     rc_online;
  Referee  referee;
  uint8_t  brain_mode;  ///< 上位机模式（原 Brain.Autoaim.Mode）
  uint8_t  is_fire;     ///< 视觉允许开火
  float    pitch_angle; ///< 云台 pitch IMU 角度（度）
  int16_t  plate_rpm;   ///< 拨盘 M2006 转速
};

class Shooter
{
public:
  Shooter();

  /** @brief 原 AmmoBoosterInit 的拨盘部分 */
  void init(void);

  /** @brief 原 ShootPlantControl；结果在 plate_output */
  void control(const ShootInput &in);

  int32_t plate_output; ///< M2006 电流指令（已按原工程 ±10000 限幅）

  float    plate_angle;
  float    target_angle;
  int16_t  shoot_num;

private:
  CubotPid _run_pid_angle; ///< 原 RunPID_angle（实际当速度环用）
  float    _delta_angle;
  float    _angle_sense;
  float    _plate_out;
  uint32_t _shoot_cut;
  uint16_t _fire_rate;
  uint16_t _fire_divider;
  uint8_t  _fire_margin;
  uint8_t  _shoot_rest_flag;
  uint8_t  _heat_status;
  int16_t  _jam;
};

#endif // __SHOOT_HPP__
