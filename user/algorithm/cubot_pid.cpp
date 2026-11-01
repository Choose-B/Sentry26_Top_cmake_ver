#include "cubot_pid.hpp"

#include <math.h>


bool CubotPid::_rc_online = false;


void CubotPid::init(float kp, float ki, float kd, float detach, float lpf_freq)
{
  _detach  = detach;
  _dt      = 0.001f;
  _kp      = kp;
  _ki      = ki;
  _kd      = kd;
  _kp_part = 0.0f;
  _ki_part = 0.0f;
  _kd_part = 0.0f;
  // TODO(原工程bug)：一阶低通系数应为 dt / (1/(2πf) + dt)，原代码写成了 1/2·π·f（截止频率远低于预期，微分项几乎被滤没）。
  //                  为保持行为一致照搬；修正后微分项会明显变大，需要同时重调 Kd。
  _lpf_dpart.coefficient = _dt / ((1.0f / 2.0f * 3.1415f * lpf_freq) + _dt);
  _lpf_dpart.last_output = 0.0f;
}


float CubotPid::calc(float feedback)
{
  _kp_part = _error * _kp;

  // 积分（含抗饱和反馈项）
  _ki_part += _error * _ki * _dt + _anti_windup;

  // 积分分离
  if (fabsf(_error) > _detach || fabsf(_error) < 0.05f || !_rc_online)
  {
    _ki_part = 0.0f;
  }

  // 微分先行：对反馈求导后低通
  _kd_part_raw = (feedback - _last_measure) / _dt;
  _lpf_dpart.calc(_kd_part_raw);
  _kd_part      = _kd * _lpf_dpart.output;
  _last_measure = feedback;

  _out_raw = _kp_part + _ki_part + _kd_part;
  _out     = _kp_part + _ki_part + _kd_part;
  // TODO(原工程bug)：原代码 AmplitudeLimit(Out, 25000) 的返回值被丢弃，输出实际不限幅，
  //                  于是 Out == Out_Raw，下面的反算抗饱和恒为 0。照搬（不限幅）。

  if (_ki_part != 0.0f)
  {
    _anti_windup = (_out - _out_raw) * (1.0f / _ki_part) * 0.5f;
  }
  else
  {
    _anti_windup = 0.0f;
  }
  return _out;
}


float CubotPid::speed(float target, float feedback)
{
  _dt    = 0.001f;
  _error = target - feedback;
  return calc(feedback);
}


float CubotPid::angle(float target, float feedback)
{
  _dt    = 0.001f;
  _error = target - feedback;
  if (_error > 180.0f)
  {
    _error -= 360.0f;
  }
  if (_error < -180.0f)
  {
    _error += 360.0f;
  }
  return calc(feedback);
}
