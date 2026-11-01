/**
 * @file imu_task.hpp
 * @brief IMU 相关任务
 *
 * @details imu_task（1 kHz）：MPU6050 初始化 + 零偏标定 → 置"MPU 就绪" → 周期读 gyro Z 积分（原 TIM13_Task）。
 *          dm_imu_cali_task（一次性）：等 MPU 就绪 → 达妙 IMU 下发配置 + 零偏标定 → 自行删除。
 *          原工程顺序：MPU6050_Init → 开定时器（控制开始跑）→ DM_IMU_Run → DM_IMU_Calibration（主循环里阻塞），这里保持一致。
 */

#ifndef __IMU_TASK_HPP__
#define __IMU_TASK_HPP__

/** @brief MPU6050 读取 / 积分任务 */
void imu_task(void *argument);

/** @brief 达妙 IMU 配置 + 标定任务（完成后自删） */
void dm_imu_cali_task(void *argument);

/** @brief 阻塞等待 MPU6050 初始化完成（控制任务启动时调用） */
void imu_wait_mpu_ready(void);

#endif // __IMU_TASK_HPP__
