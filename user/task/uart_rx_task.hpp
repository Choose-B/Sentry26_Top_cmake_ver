/**
 * @file uart_rx_task.hpp
 * @brief 串口接收任务（通用）：阻塞在 BspUart::receive()，把收到的字节交给对应协议的 feed 函数
 *
 * @details 原工程每个串口一个 IDLE 中断回调；库的 BspUart 把 DMA 数据推进流缓冲，这里一个串口一个任务取数据。
 *          用法：static const UartRxBinding b = {&bsp_uart_rc, et08_feed};
 *                xTaskCreate(uart_rx_task, "rx_rc", ..., (void *)&b, ...);
 */

#ifndef __UART_RX_TASK_HPP__
#define __UART_RX_TASK_HPP__

#include "bsp_uart.hpp"

#include <stddef.h>
#include <stdint.h>

/** @brief 串口与协议解析函数的绑定（必须是静态存储期对象） */
struct UartRxBinding
{
  BspUart<128> *uart;
  void (*feed)(const uint8_t *data, size_t len);
};

/** @brief 串口接收任务入口，argument 为 const UartRxBinding * */
void uart_rx_task(void *argument);

#endif // __UART_RX_TASK_HPP__
