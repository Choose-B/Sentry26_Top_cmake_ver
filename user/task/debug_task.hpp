/**
 * @file debug_task.hpp
 * @brief 调试打印任务：UART7 输出 Vofa 格式（原 TIM14_Task 末尾的 UsartDmaPrintf，每 2 ms 一行，与原车速率一致）
 */

#ifndef __DEBUG_TASK_HPP__
#define __DEBUG_TASK_HPP__

/** @brief 调试打印任务入口 */
void debug_task(void *argument);

#endif // __DEBUG_TASK_HPP__
