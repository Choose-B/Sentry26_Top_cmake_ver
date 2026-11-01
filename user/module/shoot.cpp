#include "shoot.hpp"

#include "brain.hpp"
#include "robot_config.hpp"

#include <math.h>


static constexpr int32_t PLATE_OUTPUT_LIMIT = 10000; // 原 CURRENT_LIMIT_FOR_2006


Shooter::Shooter()
  : plate_output(0), plate_angle(0.0f), target_angle(0.0f), shoot_num(0), _run_pid_angle(), _delta_angle(0.0f),
    _angle_sense(0.0f), _plate_out(0.0f), _shoot_cut(0U), _fire_rate(0U), _fire_divider(0U), _fire_margin(0U),
    _shoot_rest_flag(0U), _heat_status(0U), _jam(0)
{
}


void Shooter::init(void)
{
  // 原 pid_load_angle = (8, 5, -50, 0, 30)
  _run_pid_angle.init(8.0f, 5.0f, -50.0f, 0.0f, 30.0f);
  _fire_rate   = 8000;
  _fire_margin = 60;
  _angle_sense = 0.1689f;
}


void Shooter::control(const ShootInput &in)
{
  const Referee &ref = in.referee;
  const int      rpm = in.plate_rpm;

  _heat_status = (ref.cooling_heat >= (ref.cooling_limit - _fire_margin)) ? 0 : 1;

  // 拨盘角度积分：原工程每拍 rpm × 0.001 × 0.1689（2 ms 一拍）。
  // 1 kHz 下每拍积分量减半，才能让"36° 一发"对应的真实转角与原车一致；死区阈值同比例缩小。
  _delta_angle = rpm * 0.001f * _angle_sense / static_cast<float>(TICK_SCALE);
  if (fabsf(_delta_angle) > 0.005f / static_cast<float>(TICK_SCALE))
  {
    plate_angle += _delta_angle;
  }

  if (in.rc_online && _heat_status == 1)
  {
    if (ref.cooling_heat >= (ref.cooling_limit - _fire_margin - 70))
    {
      _fire_divider = ORIGIN_TICKS(125);
    }
    else
    {
      if (ref.posture == 3)
      {
        _fire_divider = ORIGIN_TICKS(100);
      }
      if (ref.posture == 1)
      {
        _fire_divider = ORIGIN_TICKS(25);
      }
    }
    if (in.brain_mode == BRAIN_MODE_SMALL_BUFF || in.brain_mode == BRAIN_MODE_BIG_BUFF)
    {
      _fire_divider = ORIGIN_TICKS(500);
    }
    if (ref.game_prograss != 4)
    {
      _fire_divider = ORIGIN_TICKS(50);
    }

    if (_shoot_rest_flag)
    {
      _shoot_cut++;
    }
    // 补充：比赛中 posture 还没收到（0）时分频保持初值 0，原代码 Shoot_Cut % 0 是未定义行为；
    //       这里按 Cortex-M7 硬件除零结果（商 0）处理，即 x % 0 == x，与原车实际表现一致
    const uint32_t cut_mod = (_fire_divider == 0U) ? _shoot_cut : (_shoot_cut % _fire_divider);
    if (cut_mod == 0U)
    {
      _shoot_rest_flag = 0;
    }

    if ((in.rc.s1 == 1 || ref.game_prograss == 4) && ((in.rc.s2 != 2) || (in.rc.s2 == 2 && in.is_fire == 1)) &&
        _shoot_rest_flag == 0) // 原条件里的 shoot_num >= 0（无符号恒真）省略
    {
      if (in.brain_mode == BRAIN_MODE_SMALL_BUFF || in.brain_mode == BRAIN_MODE_BIG_BUFF)
      {
        if (in.pitch_angle > 20.0f)
        {
          target_angle += 36;
        }
        else
        {
          target_angle += 18;
        }
      }
      else
      {
        target_angle += 36;
      }
      shoot_num++;
      _shoot_rest_flag = 1;
      _shoot_cut       = 0;
    }
  }

  if (target_angle - plate_angle > 5)
  {
    _plate_out = _run_pid_angle.speed(_fire_rate, rpm);
  }
  else
  {
    _plate_out = _run_pid_angle.speed(0, rpm);
  }

  // 堵转：目标未到且转速 < 400 持续 900 拍（原 1.8 s）→ 反转到 1600 拍（原 3.2 s）
  if (target_angle - plate_angle > 5 && rpm < 400)
  {
    _jam++;
    if (_jam >= static_cast<int16_t>(ORIGIN_TICKS(900)))
    {
      target_angle = plate_angle + 6;
      _jam++;
      _plate_out = _run_pid_angle.speed(-2000, rpm);
      if (_jam > static_cast<int16_t>(ORIGIN_TICKS(1600)))
      {
        _jam = 0;
      }
    }
  }
  else
  {
    _jam = 0;
  }

  // 原 MotorFillData(int32) + MotorOutputLimit
  if (!(_plate_out == _plate_out)) // NaN
  {
    plate_output = 0;
  }
  else if (_plate_out >= static_cast<float>(PLATE_OUTPUT_LIMIT))
  {
    plate_output = PLATE_OUTPUT_LIMIT;
  }
  else if (_plate_out <= static_cast<float>(-PLATE_OUTPUT_LIMIT))
  {
    plate_output = -PLATE_OUTPUT_LIMIT;
  }
  else
  {
    plate_output = static_cast<int32_t>(_plate_out);
  }
}
