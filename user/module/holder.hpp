/**
 * @file holder.hpp
 * @brief 云台（小 yaw GM6020 + pitch 达妙电机）控制，移植自原工程 holder.c（DEBUG_HOLDER == 0 分支）
 *
 * @details 模式（ET08 拨杆 s2）：
 *            s2 = 1：手动，摇杆积分目标角；
 *            s2 = 2 或比赛中（game_prograss == 4）且视觉在线：自瞄——Cruise 正弦扫描 / Lock 跟随视觉目标；
 *            s2 = 3：保持。
 *          控制律：
 *            Yaw_S：外环角度（Lock 时用 IMU 角度，否则用编码器角度）+ 目标差分前馈，内环角速度（IMU − MPU6050）；
 *            Pitch：重力前馈 + 外环 IMU 角度 + 目标差分前馈 + 内环角速度，输出力矩限幅 ±8 Nm（MIT 纯力矩）。
 *            重力前馈的参数由 RLS 在线辨识（PitchGravity，初值 = 原固定拟合参数，见 pitch_gravity.hpp）。
 *          角度单位：度；角速度：rad/s（与原工程一致，混用照搬）。
 */

#ifndef __HOLDER_HPP__
#define __HOLDER_HPP__

#include "cubot_pid.hpp"
#include "device_dm_imu.hpp"
#include "device_dm_motor.hpp"
#include "device_et08.hpp"
#include "device_mpu6050.hpp"
#include "interboard.hpp"
#include "lpf.hpp"
#include "pitch_gravity.hpp"

#include <stdint.h>

struct Brain;

/** @brief 单轴状态（原 Holder_Motor_Info） */
struct HolderAxis
{
  float   target_angle;
  float   gyro_angle;
  float   gyro_angle_speed;
  float   can_angle;
  int16_t can_angle_speed;
  float   sensitivity;
  DualPid pid;
  float   v1; ///< TD 跟踪值
  float   v2; ///< TD 微分
};

/** @brief 本拍控制输入 */
struct HolderInput
{
  Et08Data        rc;
  Referee         referee;
  bool            vision_online;
  DmImuData       imu;
  Mpu6050Data     mpu;
  int16_t         yaw_s_ecd;   ///< GM6020 原始编码器值
  int16_t         yaw_s_rpm;   ///< GM6020 转速
  DmMotorFeedback pitch_motor; ///< 达妙 pitch 反馈
  bool            pitch_valid; ///< pitch 电机在线且使能、IMU 姿态有效：本拍可用于重力参数辨识
  uint32_t        tick_ms;     ///< 系统时间（原 HAL_GetTick）
};

class Holder
{
public:
  Holder();

  /** @brief 原 HolderInit_Top：PID 参数、灵敏度 */
  void init(void);

  /** @brief 原 HolderControl_Top：算出 yaw_s_output / pitch_torque */
  void control(const HolderInput &in, const Brain &brain);

  HolderAxis pitch;
  HolderAxis yaw_s;

  int32_t yaw_s_output; ///< GM6020 电压指令（已按原工程 ±29000 限幅）
  float   pitch_torque; ///< 达妙 pitch 力矩（Nm，已限幅 ±8）

  PitchGravity pitch_gravity; ///< pitch 重力前馈（RLS 在线辨识）；调试器看 pitch_gravity._rls

private:
  float yaw_ff_speed(float target);
  float pitch_ff_speed(float target);

  float _yaw_targets[6];
  float _pitch_targets[6];
  Lpf   _lpf_pitch_vision;
  Lpf   _lpf_yaw_vision;
};

/** @brief GM6020 编码器 → 角度（度），按原工程 MotorEcdtoAngle：以 offset 为中心 ±半圈 */
float gm6020_ecd_to_angle(int16_t ecd, uint16_t ecd_offset);

#endif // __HOLDER_HPP__
