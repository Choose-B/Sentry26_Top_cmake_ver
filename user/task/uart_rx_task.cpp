#include "uart_rx_task.hpp"

#include "status.hpp"

#include "FreeRTOS.h" // IWYU pragma: keep
#include "task.h"


void uart_rx_task(void *argument)
{
  const UartRxBinding *b = static_cast<const UartRxBinding *>(argument);
  configASSERT(b != nullptr && b->uart != nullptr && b->feed != nullptr);
  SysFlagWaitRunning();

  uint8_t buf[64];
  for (;;)
  {
    size_t n = 0U;
    (void)b->uart->receive(buf, sizeof(buf), portMAX_DELAY, &n);
    if (n > 0U)
    {
      b->feed(buf, n);
    }
    else
    {
      vTaskDelay(1); // 接收出错（例如串口恢复中）时别空转
    }
  }
}
