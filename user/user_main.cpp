#include "user_main.hpp"

#include "board_cfg.hpp"
#include "brain.hpp"
#include "control_task.hpp"
#include "debug_task.hpp"
#include "imu_task.hpp"
#include "interboard.hpp"
#include "robot_config.hpp"
#include "uart_rx_task.hpp"

#include "FreeRTOS.h" // IWYU pragma: keep (configASSERT)
#include "task.h"


/* ==================== 串口协议入口 ==================== */

static void et08_feed(const uint8_t *data, size_t len) { et08.feed(data, len); }
static void dm_imu_feed(const uint8_t *data, size_t len) { dm_imu.feed(data, len); }

static const UartRxBinding rx_rc     = {&bsp_uart_rc, et08_feed};
static const UartRxBinding rx_vision = {&bsp_uart_vision, brain_vision_feed};
static const UartRxBinding rx_lidar  = {&bsp_uart_lidar, brain_lidar_feed};
static const UartRxBinding rx_dmimu  = {&bsp_uart_dmimu, dm_imu_feed};


/* ==================== 业务任务初始化 ==================== */

void user_init(void)
{
  // 模块初始化：CAN 接收节点注册、队列创建（必须在 system_start() 之前）
  configASSERT(interboard_init(bsp_can2) == Status::OK);
  configASSERT(brain_init() == Status::OK);
  control_init();

  // 每个业务一行断言：任务创建失败（多半是 FreeRTOS 堆不够）就地停机。栈深单位是字（4 字节）。
  configASSERT(xTaskCreate(control_task, "control", CONTROL_TASK_STACK, NULL, CONTROL_TASK_PRIORITY, NULL) == pdPASS);
  configASSERT(xTaskCreate(imu_task, "imu", IMU_TASK_STACK, NULL, IMU_TASK_PRIORITY, NULL) == pdPASS);
  configASSERT(xTaskCreate(dm_imu_task, "dm_imu", IMU_TASK_STACK, NULL, IMU_TASK_PRIORITY, NULL) == pdPASS);
  configASSERT(xTaskCreate(dm_imu_cali_task, "dmimu_cali", IMU_TASK_STACK, NULL, UART_RX_TASK_PRIORITY - 1, NULL) == pdPASS);
  configASSERT(xTaskCreate(uart_rx_task, "rx_rc", UART_RX_TASK_STACK, (void *)&rx_rc, UART_RX_TASK_PRIORITY, NULL) == pdPASS);
  configASSERT(xTaskCreate(uart_rx_task, "rx_vision", UART_RX_TASK_STACK, (void *)&rx_vision, UART_RX_TASK_PRIORITY, NULL) == pdPASS);
  configASSERT(xTaskCreate(uart_rx_task, "rx_lidar", UART_RX_TASK_STACK, (void *)&rx_lidar, UART_RX_TASK_PRIORITY, NULL) == pdPASS);
  configASSERT(xTaskCreate(uart_rx_task, "rx_dmimu", UART_RX_TASK_STACK, (void *)&rx_dmimu, UART_RX_TASK_PRIORITY, NULL) == pdPASS);
  configASSERT(xTaskCreate(debug_task, "debug", DEBUG_TASK_STACK, NULL, DEBUG_TASK_PRIORITY, NULL) == pdPASS);
}
