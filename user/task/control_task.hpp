/**
 * @file control_task.hpp
 * @brief 主控制任务（1 kHz）：原工程 TIM14_Task 的全部内容（除调试打印，见 debug_task）
 *
 * @details 每拍顺序与原 TIM14_Task 一致：
 *            1. 取出这一拍之前收到的视觉 / 雷达帧并解包（原来在串口中断里，改写云台目标角）
 *            2. 在线检测
 *            3. 发自瞄帧（2 ms）、雷达帧（4 ms）、上下板帧（4 ms 轮流）
 *            4. 前哨站标志、上位机模式
 *            5. 遥控可控：云台（每 20 ms 改为重新使能达妙电机一次）+ 摩擦轮 + 拨盘（摩擦轮到速才出弹）；
 *               否则输出清零、失能达妙电机
 *            6. 电机输出：DJI 由库的 can_tx 合帧发送，达妙 MIT 帧在这里直接发送
 */

#ifndef __CONTROL_TASK_HPP__
#define __CONTROL_TASK_HPP__

#include <stdint.h>

/** @brief 调试观察量（原 TIM14_Task 末尾 UsartDmaPrintf 的字段） */
struct ControlDebugView
{
  float   pitch_shell_error;
  float   yaw_s_shell_error;
  float   pitch_target;
  float   yaw_s_target;
  float   pitch_gyro_angle;
  float   yaw_s_gyro_angle;
  float   autoaim_pitch;
  float   autoaim_yaw;
  uint8_t is_fire;
};

/** @brief 初始化控制对象（PID 参数等；调度器启动前调用） */
void control_init(void);

/** @brief 控制任务入口 */
void control_task(void *argument);

/** @brief 读取调试观察量快照 */
ControlDebugView control_debug_view(void);

#endif // __CONTROL_TASK_HPP__
