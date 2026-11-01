#include "holder.hpp"

#include "brain.hpp"
#include "user_math.hpp"

#include <math.h>
#include <string.h>


/* 与原工程 holder.c 一致 */
static constexpr float YAW_TD   = 250.0f;
static constexpr float PITCH_TD = 400.0f;
// TODO(1kHz调参)：目标差分前馈按"6 个采样"取差分，1 kHz 下同样的目标变化率得到的差分只有原来一半，等效前馈减半；
//                 若要与原车一致，两个系数先各乘 2 再上车微调。
static constexpr float YAW_FFK   = 28.0f;
static constexpr float PITCH_FFK = 11.5f;

static constexpr uint16_t YAW_S_ECD_OFFSET = 4085U;

/* 原 GM6020 限幅（CURRENT_LIMIT_FOR_6020）；库 DjiMotor::FillData 还会再按电压模式协议上限 25000 限一次 */
static constexpr int32_t YAW_S_OUTPUT_LIMIT = 29000;


float gm6020_ecd_to_angle(int16_t ecd, uint16_t ecd_offset)
{
  // 原工程 ECD_RANGE_FOR_6020 = 8191（不是 8192），半圈按整数除法 4095，照搬
  const int32_t full_range = 8191;
  int32_t       e          = ecd;
  if (ecd_offset < (full_range / 2))
  {
    if (e > static_cast<int32_t>(ecd_offset) + full_range / 2)
    {
      e = e - full_range;
    }
  }
  else
  {
    if (e < static_cast<int32_t>(ecd_offset) - full_range / 2)
    {
      e = e + full_range;
    }
  }
  return 0.043945f * static_cast<float>(e - static_cast<int32_t>(ecd_offset));
}


/** @brief 原 Holder_TD：二阶跟踪微分器（输出未参与控制，照搬保留） */
static float holder_td(HolderAxis &axis, float expect, float r, float h)
{
  const double fh = -r * r * (axis.v1 - expect) - 2 * r * axis.v2;
  axis.v1 += axis.v2 * h;
  axis.v2 += static_cast<float>(fh * h);
  return axis.v1;
}


/** @brief float 输出 → 原 Motor.Data.Output（int32）→ 原 MotorOutputLimit */
static int32_t to_motor_output(float out, int32_t limit)
{
  if (!(out < static_cast<float>(limit))) // 同时挡住 NaN
  {
    return (out != out) ? 0 : limit;
  }
  if (out < static_cast<float>(-limit))
  {
    return -limit;
  }
  return static_cast<int32_t>(out);
}


Holder::Holder()
  : pitch(), yaw_s(), yaw_s_output(0), pitch_torque(0.0f), pitch_gravity(), _yaw_targets{}, _pitch_targets{}, _lpf_pitch_vision(0.4f),
    _lpf_yaw_vision(0.75f)
{
}


void Holder::init(void)
{
  // 原 PID_Init 里的云台参数
  // TODO(1kHz调参)：原工程按 dt = 0.001 写、实际 2 ms 一拍；1 kHz 下积分在真实时间上变快一倍、微分变小一半。
  //                 若要与原车等效，可先取 Ki × 0.5、Kd × 2 作为起点再上车调。
  pitch.pid.shell.init(0.34f, 0.34f, -0.3f, 3.2f, 30.0f);
  pitch.pid.core.init(0.32f, 4.0f, 0.0f, 0.5f, 30.0f);
  yaw_s.pid.shell.init(0.4f, 8.0f, 0.3f, 5.0f, 30.0f);
  yaw_s.pid.core.init(2800.0f, 0.0f, 1000.0f, 2.0f, 30.0f);
  pitch.sensitivity = 0.00085f;
  yaw_s.sensitivity = 0.00085f;
  // 默认配置合法，init() 不会失败；万一失败 RLS 不更新、predict 用全 0 参数（前馈为 0），可在调试器里看 _rls._init
  (void)pitch_gravity.init();
}


float Holder::yaw_ff_speed(float target)
{
  for (int i = 5; i > 0; i--)
  {
    _yaw_targets[i] = _yaw_targets[i - 1];
  }
  _yaw_targets[0] = target;
  const float d   = (_yaw_targets[0] + _yaw_targets[1] + _yaw_targets[2] - _yaw_targets[3] - _yaw_targets[4] -
                   _yaw_targets[5]) / (6 - 1) / (6 / 2);
  return YAW_FFK * d;
}


float Holder::pitch_ff_speed(float target)
{
  for (int i = 5; i > 0; i--)
  {
    _pitch_targets[i] = _pitch_targets[i - 1];
  }
  _pitch_targets[0] = target;
  const float d     = (_pitch_targets[0] + _pitch_targets[1] + _pitch_targets[2] - _pitch_targets[3] -
                   _pitch_targets[4] - _pitch_targets[5]) / (6 - 1) / (6 / 2);
  return PITCH_FFK * d;
}


void Holder::control(const HolderInput &in, const Brain &brain)
{
  const Et08Data &rc = in.rc;

  if (rc.s2 == 1)
  {
    yaw_s.target_angle -= ((rc.ch2 - 1024) * yaw_s.sensitivity);
    pitch.target_angle += ((rc.ch3 - 1024) * pitch.sensitivity);
  }
  if (rc.s2 == 2 || in.referee.game_prograss == 4)
  {
    if (in.vision_online || rc.s2 == 2)
    {
      if (brain.autoaim.mode == AimState::CRUISE)
      {
        const float t = static_cast<float>(in.tick_ms);
        if (brain.autoaim.Mode == BRAIN_MODE_OUTPOST)
        {
          yaw_s.target_angle = 15 * sinf(t / 800.0f);
          pitch.target_angle = 2 * sinf(t / 400.0f) + 10;
        }
        else
        {
          yaw_s.target_angle = 30 * sinf(t / 400.0f);
          pitch.target_angle = 20 * sinf(t / 200.0f);
        }
      }
      else if (brain.autoaim.mode == AimState::LOCK)
      {
        holder_td(pitch, pitch.target_angle, PITCH_TD, 0.001f);
        holder_td(yaw_s, yaw_s.target_angle, YAW_TD, 0.001f);
      }
    }
  }

  // 反馈（DMIMU_ENABLE 分支）
  yaw_s.can_angle        = gm6020_ecd_to_angle(in.yaw_s_ecd, YAW_S_ECD_OFFSET);
  yaw_s.can_angle_speed  = in.yaw_s_rpm;
  yaw_s.gyro_angle       = in.imu.yaw;
  yaw_s.gyro_angle_speed = in.imu.gyro[2] - in.mpu.gyro[2];

  pitch.can_angle        = in.pitch_motor.position;
  pitch.can_angle_speed  = static_cast<int16_t>(in.pitch_motor.velocity);
  pitch.gyro_angle       = in.imu.roll;
  pitch.gyro_angle_speed = in.imu.gyro[0];

  pitch.target_angle = float_constrain(pitch.target_angle, -34, 25);
  pitch.target_angle = _lpf_pitch_vision.calc(pitch.target_angle);

  float yaw_out;
  if (rc.s2 == 2 && brain.autoaim.mode == AimState::LOCK)
  {
    yaw_s.target_angle = _lpf_yaw_vision.calc(yaw_s.target_angle);
    yaw_out = yaw_s.pid.core.speed(yaw_s.pid.shell.angle(yaw_s.target_angle, yaw_s.gyro_angle) + yaw_ff_speed(yaw_s.target_angle),
                                   yaw_s.gyro_angle_speed);
  }
  else
  {
    yaw_s.target_angle = float_constrain(yaw_s.target_angle, -35, 35);
    yaw_out = yaw_s.pid.core.speed(yaw_s.pid.shell.angle(yaw_s.target_angle, yaw_s.can_angle) + yaw_ff_speed(yaw_s.target_angle),
                                   yaw_s.gyro_angle_speed);
  }
  yaw_s_output = to_motor_output(yaw_out, YAW_S_OUTPUT_LIMIT);

  // 重力参数辨识：本拍的角度 / 角速度配上一拍发出去的力矩（准静止时两者对应同一个平衡状态）
  (void)pitch_gravity.observe(pitch.gyro_angle, pitch.target_angle, pitch.gyro_angle_speed, pitch_torque, in.pitch_valid);

  float pitch_out = pitch_gravity.feedforward(pitch.gyro_angle) +
                    pitch.pid.core.speed(pitch.pid.shell.angle(pitch.target_angle, pitch.gyro_angle) + pitch_ff_speed(pitch.target_angle),
                                         pitch.gyro_angle_speed);
  pitch_torque = float_constrain(pitch_out, -8, 8);
}
