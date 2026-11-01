/**
 * @file cubot_pid.hpp
 * @brief 原工程 pid.c 的 SinglePID / DualPID 移植（行为逐位照搬）
 *
 * @details 没有改用库里的 algorithm/pid.hpp：原实现有几处库 PID 没有的行为，换用会改变控制效果——
 *          - 角度环误差 ±180° 回绕；
 *          - 微分先行（对反馈求导）并过一阶低通；
 *          - 积分分离条件：|误差| > 分离阈值、|误差| < 0.05、或遥控器离线时积分清零。
 *          dt 固定 0.001（原工程实际 2 ms 一拍；本工程 1 kHz 后 dt 名副其实，增益需要重新调参）。
 */

#ifndef __CUBOT_PID_HPP__
#define __CUBOT_PID_HPP__

#include "lpf.hpp"

class CubotPid
{
public:
  CubotPid() = default;

  /**
   * @brief 初始化（原 BasePID_Init）
   * @param kp,ki,kd     增益
   * @param detach       积分分离阈值
   * @param lpf_freq     微分低通截止频率（Hz）
   */
  void init(float kp, float ki, float kd, float detach, float lpf_freq);

  /** @brief 速度环（原 BasePID_SpeedControl） */
  float speed(float target, float feedback);

  /** @brief 角度环：误差 ±180° 回绕（原 BasePID_AngleControl） */
  float angle(float target, float feedback);

  float error(void) const { return _error; }
  float out(void) const { return _out; }

  /** @brief 遥控器在线标志：离线时所有 PID 积分清零（原工程直接读全局 rc_Ctrl_et.isOnline） */
  static void set_rc_online(bool online) { _rc_online = online; }

private:
  float calc(float feedback);

  float _kp = 0.0f, _ki = 0.0f, _kd = 0.0f;
  float _dt = 0.001f;
  float _error        = 0.0f;
  float _kp_part      = 0.0f;
  float _ki_part      = 0.0f;
  float _kd_part      = 0.0f;
  float _kd_part_raw  = 0.0f;
  float _detach       = 0.0f;
  float _last_measure = 0.0f;
  float _anti_windup  = 0.0f;
  float _out          = 0.0f;
  float _out_raw      = 0.0f;
  Lpf   _lpf_dpart;

  static bool _rc_online;
};

/** @brief 双环 PID（外环角度、内环速度） */
struct DualPid
{
  CubotPid shell; ///< 外环（角度）
  CubotPid core;  ///< 内环（速度）
};

#endif // __CUBOT_PID_HPP__
