/**
 * @file shoot.hpp
 * @brief 拨盘（M2006）发射控制，移植自原工程 shoot.c（SHOOT_PLANT_VERSON == 1）
 *
 * @details 拨盘：热量门限 → 射击分频 → 每发拨盘目标 +36°（打符低 pitch 时 +18°）→ 单速度环（8000 rpm / 0）→ 堵转反转。
 *          摩擦轮（M3508 ×2，原工程 FrictionWheelControl 被注释，本工程新增）：开关 → 斜坡目标转速 → 速度环；
 *          两轮都到速（且在线）才算就绪，拨盘只在摩擦轮就绪时出弹，未就绪时丢弃未完成的拨弹目标。
 *          所有"拍数"常量按 ORIGIN_TICKS() 换算，保持与原车真实时间一致。
 */

#ifndef __SHOOT_HPP__
#define __SHOOT_HPP__

#include "cubot_pid.hpp"
#include "device_et08.hpp"
#include "interboard.hpp"
#include "pid.hpp"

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
  bool     fric_ready;  ///< 摩擦轮已到速（FrictionWheel::ready），未就绪不出弹
};


/** @brief 本拍摩擦轮控制输入 */
struct FrictionInput
{
  bool    enable;    ///< 是否开摩擦轮
  int16_t rpm_l;     ///< 左轮 M3508 转速
  int16_t rpm_r;     ///< 右轮 M3508 转速
  bool    online_l;  ///< 左轮电调在线
  bool    online_r;  ///< 右轮电调在线
};


/**
 * @brief 摩擦轮（M3508 ×2）速度控制
 * @details 开启时目标转速按斜坡爬升（从当前实际转速起步，避免反复开关时先刹车再加速）；
 *          关闭时输出 0 让轮子自由滑停，并清空 PID 状态。
 */
class FrictionWheel
{
public:
  void init(void);

  void control(const FrictionInput &in);

  /** @brief 两轮都在线、斜坡已到顶、实际转速与目标偏差在容差内 */
  bool ready(void) const { return _ready; }

  int16_t output_l = 0; ///< 左轮电流指令
  int16_t output_r = 0; ///< 右轮电流指令
  float   ramp_rpm = 0.0f; ///< 当前斜坡目标转速（绝对值）

private:
  PID  _pid_l;
  PID  _pid_r;
  bool _enabled = false;
  bool _ready   = false;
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
