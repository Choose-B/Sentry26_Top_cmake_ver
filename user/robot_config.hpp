/**
 * @file robot_config.hpp
 * @brief Top 板业务全局常量：控制周期、原工程 500 Hz 节拍到 1 kHz 的换算
 *
 * @details 原工程（Keil 裸机）业务跑在 TIM14 中断里，实际频率 500 Hz（120 MHz / 240 / 1000），
 *          代码里按"拍"计的常量（射击分频、堵转计时、发送分频……）都以 2 ms 一拍为准。
 *          本工程控制任务 1 kHz，凡是"拍数"类常量一律乘 TICK_SCALE，保证与原车真实时间一致；
 *          PID / 低通 / 前馈等增益保持原值（需要上车重新调参，见各处 TODO）。
 */

#ifndef __ROBOT_CONFIG_HPP__
#define __ROBOT_CONFIG_HPP__

#include <stdint.h>

/* ==================== 控制周期 ==================== */

#define CTRL_PERIOD_MS      1U   ///< 控制任务周期（ms）
#define ORIGIN_PERIOD_MS    2U   ///< 原工程 TIM14 实际周期（ms）
#define TICK_SCALE          (ORIGIN_PERIOD_MS / CTRL_PERIOD_MS) ///< 原拍数 → 新拍数的倍率

/** @brief 原工程拍数换算成本工程拍数（保持真实时间不变） */
#define ORIGIN_TICKS(n)     ((n) * TICK_SCALE)

/* ==================== 在线检测（单位 ms，sys_task 每 1 ms 调 Online::update()） ==================== */

#define RC_TIMEOUT_MS       200U ///< 原工程：接收机 100 拍（200 ms）无有效帧判离线
#define VISION_TIMEOUT_MS   200U ///< 原工程：视觉 100 拍
#define LIDAR_TIMEOUT_MS    200U ///< 原工程：雷达 100 拍

/* ==================== 任务优先级 / 栈深（字） ==================== */
// 库任务：CAN rx/tx +8、sys +7；业务任务低于它们

#define CONTROL_TASK_PRIORITY  (tskIDLE_PRIORITY + 5)
#define IMU_TASK_PRIORITY      (tskIDLE_PRIORITY + 4)
#define UART_RX_TASK_PRIORITY  (tskIDLE_PRIORITY + 3)
#define DEBUG_TASK_PRIORITY    (tskIDLE_PRIORITY + 1)

#define CONTROL_TASK_STACK     768
#define IMU_TASK_STACK         512
#define UART_RX_TASK_STACK     256
#define DEBUG_TASK_STACK       768 // printf 浮点格式化（newlib vsnprintf）吃栈

#endif // __ROBOT_CONFIG_HPP__
