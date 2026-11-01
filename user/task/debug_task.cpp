#include "debug_task.hpp"

#include "board_cfg.hpp"
#include "control_task.hpp"
#include "robot_config.hpp"

#include "status.hpp"

#include "FreeRTOS.h" // IWYU pragma: keep
#include "task.h"


void debug_task(void *argument)
{
  (void)argument;
  SysFlagWaitRunning();

  TickType_t wake = xTaskGetTickCount();
  for (;;)
  {
    const ControlDebugView v = control_debug_view();
    // 自瞄调试字段（与原工程一致）
    (void)bsp_uart_debug.printf("%.2f, %.2f, %.2f, %.2f, %.2f, %.2f, %.2f, %.2f, %d\r\n", v.pitch_shell_error,
                                v.yaw_s_shell_error, v.pitch_target, v.yaw_s_target, v.pitch_gyro_angle,
                                v.yaw_s_gyro_angle, v.autoaim_pitch, v.autoaim_yaw, v.is_fire);
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(ORIGIN_PERIOD_MS));
  }
}
