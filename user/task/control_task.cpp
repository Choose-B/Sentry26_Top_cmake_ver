#include "control_task.hpp"

#include "board_cfg.hpp"
#include "brain.hpp"
#include "cubot_pid.hpp"
#include "holder.hpp"
#include "imu_task.hpp"
#include "interboard.hpp"
#include "robot_check.hpp"
#include "robot_config.hpp"
#include "shoot.hpp"

#include "status.hpp"

#include "FreeRTOS.h" // IWYU pragma: keep
#include "task.h"


static Holder           holder;
static Shooter          shooter;
static FrictionWheel    friction;
static Brain            brain = {};
static ControlDebugView debug_view = {};


void control_init(void)
{
  holder.init();
  shooter.init();
  friction.init();
}


/** @brief GM6020 / M2006 的 FillData 只收 int16；输入已在模块里按原工程限幅，这里只防溢出 */
static inline int16_t to_int16(int32_t v)
{
  if (v > INT16_MAX)
  {
    return INT16_MAX;
  }
  if (v < INT16_MIN)
  {
    return INT16_MIN;
  }
  return static_cast<int16_t>(v);
}


static void publish_debug(void)
{
  ControlDebugView v;
  v.pitch_shell_error = holder.pitch.pid.shell.error();
  v.yaw_s_shell_error = holder.yaw_s.pid.shell.error();
  v.pitch_target      = holder.pitch.target_angle;
  v.yaw_s_target      = holder.yaw_s.target_angle;
  v.pitch_gyro_angle  = holder.pitch.gyro_angle;
  v.yaw_s_gyro_angle  = holder.yaw_s.gyro_angle;
  v.autoaim_pitch     = brain.autoaim.pitch;
  v.autoaim_yaw       = brain.autoaim.yaw;
  v.is_fire           = brain.autoaim.is_fire;
  taskENTER_CRITICAL();
  debug_view = v;
  taskEXIT_CRITICAL();
}


ControlDebugView control_debug_view(void)
{
  taskENTER_CRITICAL();
  const ControlDebugView copy = debug_view;
  taskEXIT_CRITICAL();
  return copy;
}


void control_task(void *argument)
{
  (void)argument;
  SysFlagWaitRunning();
  // 原工程在 MPU6050 初始化（含零偏标定）之后才打开 TIM14；达妙 IMU 标定期间控制已经在跑，这里保持一致
  imu_wait_mpu_ready();

  uint32_t   clock_time = 0U; // 原 tim14.ClockTime
  uint32_t   online_cnt = 0U; // 原 TIM14_Task 里的 i
  TickType_t wake       = xTaskGetTickCount();
  for (;;)
  {
    clock_time++;

    const Et08Data rc      = et08.snapshot();
    const Referee  referee = referee_snapshot();

    // 1. 视觉 / 雷达帧解包
    brain_apply_pending(brain, holder, rc, referee);

    // 2. 在线检测（原 RobotOnlineState）
    const RobotCheck check = robot_check_update(et08, rc);
    CubotPid::set_rc_online(check.rc_online);

    const DmImuData   imu = dm_imu.snapshot();
    const Mpu6050Data mpu = mpu6050.snapshot();

    // 3. 发送（原 RobotToBrain / TopBoardDataTrans；分频按真实时间换算）
    if (clock_time % ORIGIN_TICKS(1U) == 0U)
    {
      brain_send_autoaim(bsp_uart_vision, brain, imu);
    }
    if (clock_time % ORIGIN_TICKS(2U) == 0U)
    {
      brain_send_lidar(bsp_uart_lidar, referee);

      InterboardTx tx;
      tx.rc                = rc;
      tx.rc_online         = check.rc_online;
      tx.lidar_online      = check.lidar;
      tx.lidar_movemode    = brain.lidar.movemode;
      tx.lidar_stance      = brain.lidar.stance;
      tx.lidar_vx          = brain.lidar.vx;
      tx.lidar_vy          = brain.lidar.vy;
      tx.autoaim_all_sense = brain.autoaim.all_sense;
      tx.autoaim_mode      = static_cast<uint8_t>(brain.autoaim.mode);
      tx.yaw_s_target      = holder.yaw_s.target_angle;
      tx.mpu_yaw_total     = mpu.yaw_total_angle;
      tx.mpu_gyro_z        = mpu.gyro[2];
      interboard_send_next(bsp_can2, tx);
    }

    // 4. 前哨站标志 / 上位机模式（原工程两个分支都把 Mode 设为 EKF）
    if (referee.game_prograss == 4 && referee.game_time >= 340 && referee.shoot_num >= 180)
    {
      brain.lidar.outpost_flag = 1;
    }
    else
    {
      brain.lidar.outpost_flag = 0;
    }
    brain.autoaim.Mode = BRAIN_MODE_EKF;

    // 5. 控制
    if (check.rc_online)
    {
      online_cnt++;
      if (online_cnt % ORIGIN_TICKS(10U) == 0U)
      {
        (void)motor_pitch.enable(); // 这一拍不跑云台控制，沿用上一拍的输出
      }
      else
      {
        HolderInput hin;
        hin.rc            = rc;
        hin.referee       = referee;
        hin.vision_online = check.vision;
        hin.imu           = imu;
        hin.mpu           = mpu;
        hin.yaw_s_ecd     = motor_yaw_s.raw_data().ecd;
        hin.yaw_s_rpm     = motor_yaw_s.raw_data().rpm;
        hin.pitch_motor   = motor_pitch.snapshot();
        // 达妙状态码 1 = 使能；IMU 必须是六轴姿态（全 0 / 只有陀螺仪时角度不可信）
        hin.pitch_valid = motor_pitch.online().isOnline() == Status::OK && hin.pitch_motor.error == 1U &&
                          dm_imu.attitude_source() == DeviceDmImu::AttitudeSource::SIX_AXIS;
        hin.tick_ms       = static_cast<uint32_t>(xTaskGetTickCount() * portTICK_PERIOD_MS);
        holder.control(hin, brain);
        motor_pitch.mit_set(0.0f, 0.0f, 0.0f, 0.0f, holder.pitch_torque);
      }

      // 摩擦轮：SB 拨到 1（开火）/ 2（只开摩擦轮）或比赛中时开启；SB = 3 关闭
      FrictionInput fin;
      fin.enable   = (rc.s1 != 3U) || (referee.game_prograss == 4U);
      fin.rpm_l    = motor_fric_l.raw_data().rpm;
      fin.rpm_r    = motor_fric_r.raw_data().rpm;
      fin.online_l = motor_fric_l.online().isOnline() == Status::OK;
      fin.online_r = motor_fric_r.online().isOnline() == Status::OK;
      friction.control(fin);

      ShootInput sh;
      sh.rc          = rc;
      sh.rc_online   = check.rc_online;
      sh.referee     = referee;
      sh.brain_mode  = brain.autoaim.Mode;
      sh.is_fire     = brain.autoaim.is_fire;
      sh.pitch_angle = holder.pitch.gyro_angle;
      sh.plate_rpm   = motor_loader.raw_data().rpm;
      sh.fric_ready  = friction.ready();
      shooter.control(sh);

      (void)motor_yaw_s.FillData(to_int16(holder.yaw_s_output));
      (void)motor_pitch.mit_set(0,0,0,0,holder.pitch_torque);
      (void)motor_loader.FillData(to_int16(shooter.plate_output));
      (void)motor_fric_l.FillData(friction.output_l);
      (void)motor_fric_r.FillData(friction.output_r);
    }
    else
    {
      online_cnt = 0U;
      (void)motor_yaw_s.FillData(0);
      (void)motor_pitch.mit_set(0,0,0,0,0);
      (void)motor_loader.FillData(0);
      (void)motor_pitch.disable();

      FrictionInput fin = {};
      fin.enable        = false; // 遥控离线：摩擦轮断电滑停，PID 清零
      friction.control(fin);
      (void)motor_fric_l.FillData(0);
      (void)motor_fric_r.FillData(0);
    }

    // 6. 达妙 MIT 帧（原 DMiao_CanOutput 每拍发送）
    (void)motor_pitch.send_mit();

    publish_debug();
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(CTRL_PERIOD_MS));
  }
}
