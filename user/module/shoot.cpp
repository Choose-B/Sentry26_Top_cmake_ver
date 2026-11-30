#include "shoot.hpp"

#include "brain.hpp"
#include "robot_config.hpp"

#include <math.h>


static constexpr int32_t PLATE_OUTPUT_LIMIT = 10000; // 原 CURRENT_LIMIT_FOR_2006

/* ==================== 摩擦轮参数（TODO：上车按实测弹速调） ==================== */

static constexpr float FRIC_TARGET_RPM      = 6000.0f; ///< 目标转速（绝对值）；按裁判系统实测弹速调到上限以下
static constexpr float FRIC_RAMP_RPM_PER_MS = 10.0f;   ///< 斜坡斜率：0 → 6000 rpm 约 0.6 s
static constexpr float FRIC_READY_TOL_RPM   = 300.0f;  ///< 就绪判定：实际转速与目标的允许偏差
static constexpr float FRIC_DIR_L           = -1.0f;    ///< 左轮转向（装反了改符号，两轮必须相向把弹丸往外送）
static constexpr float FRIC_DIR_R           = 1.0f;   ///< 右轮转向
static constexpr float FRIC_OUTPUT_LIMIT    = 16000.0f; ///< C620 电流指令上限（与库 current_limit 一致）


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


/* ==================== 摩擦轮 ==================== */

void FrictionWheel::init(void)
{
  // 速度环：rpm → 电流指令；ki 按每拍累加（库 PID 不乘 dt）
  // TODO：上车调参（斜坡下误差一般在几百 rpm 以内，积分主要补稳态摩擦）
  _pid_l.kp(10.0f).ki(0.05f).kd(0.0f).limit_output(FRIC_OUTPUT_LIMIT).limit_i(8000.0f).integral_sep(1000.0f);
  _pid_r = _pid_l;
}


void FrictionWheel::control(const FrictionInput &in)
{
  if (!in.enable)
  {
    if (_enabled)
    {
      _pid_l.reset();
      _pid_r.reset();
    }
    _enabled = false;
    _ready   = false;
    ramp_rpm = 0.0f;
    output_l = 0;
    output_r = 0;
    return;
  }

  if (!_enabled)
  {
    // 刚开启：斜坡从当前实际转速（两轮沿各自正方向的平均值）起步
    const float cur = 0.5f * (in.rpm_l * FRIC_DIR_L + in.rpm_r * FRIC_DIR_R);
    ramp_rpm        = (cur > 0.0f) ? fminf(cur, FRIC_TARGET_RPM) : 0.0f;
    _enabled        = true;
  }

  ramp_rpm = fminf(ramp_rpm + FRIC_RAMP_RPM_PER_MS * static_cast<float>(CTRL_PERIOD_MS), FRIC_TARGET_RPM);

  const float tar_l = ramp_rpm * FRIC_DIR_L;
  const float tar_r = ramp_rpm * FRIC_DIR_R;
  output_l          = static_cast<int16_t>(_pid_l.calc(tar_l, in.rpm_l));
  output_r          = static_cast<int16_t>(_pid_r.calc(tar_r, in.rpm_r));

  _ready = in.online_l && in.online_r && ramp_rpm >= FRIC_TARGET_RPM &&
           fabsf(tar_l - in.rpm_l) < FRIC_READY_TOL_RPM && fabsf(tar_r - in.rpm_r) < FRIC_READY_TOL_RPM;
}


/* ==================== 拨盘 ==================== */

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

    if (in.fric_ready && (in.rc.s1 == 1 || ref.game_prograss == 4) &&
        ((in.rc.s2 != 2) || (in.rc.s2 == 2 && in.is_fire == 1)) &&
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

  // 摩擦轮没到速（未开 / 掉速 / 掉线）：丢弃还没拨完的目标，拨盘停下，避免把弹丸顶进停转的摩擦轮
  if (!in.fric_ready)
  {
    target_angle = plate_angle;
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
