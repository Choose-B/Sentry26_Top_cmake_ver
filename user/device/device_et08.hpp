/**
 * @file device_et08.hpp
 * @brief ET08 遥控接收机（SBUS，100 kbps 8E1 反相已由接收机处理）解码
 *
 * @details 移植自原工程 et08.c。数据流：uart_rx_task 从 BspUart 拉字节 → feed() 分帧解码 → 刷新在线；
 *          控制任务用 snapshot() 取一份拷贝。
 *          离线判定（原 RobotOnlineState）：200 ms 内无有效帧即离线；离线后保留最后一帧数据（与原工程一致）。
 */

#ifndef __DEVICE_ET08_HPP__
#define __DEVICE_ET08_HPP__

#include "frame_sync.hpp"
#include "online_check.hpp"

#include <stddef.h>
#include <stdint.h>

/** @brief 遥控数据（字段与原 RC_Ctrl_ET.rc 一致） */
struct Et08Data
{
  uint16_t ch0;
  uint16_t ch1;
  uint16_t ch2;
  uint16_t ch3;
  uint8_t  sA; ///< 解锁开关：1 = 解锁
  uint8_t  s1; ///< SB：1 / 2 / 3
  uint8_t  s2; ///< SC：1 / 2 / 3
  uint8_t  sD;
};

class DeviceEt08
{
public:
  explicit DeviceEt08(uint16_t timeout_ms);

  /** @brief 送入串口收到的字节（uart_rx_task 调用） */
  void feed(const uint8_t *data, size_t len);

  /** @brief 读取最新遥控数据（临界区拷贝） */
  Et08Data snapshot(void) const;

  /** @brief 接收机是否在线（200 ms 内收到过有效帧） */
  bool receiver_online(void) const;

private:
  void unpack(const uint8_t *buf);

  static constexpr size_t FRAME_LEN = 25U;
  static const uint8_t    HEADER[1];

  FrameSync<FRAME_LEN, 1> _sync;
  Et08Data                _data;
  Online                  _online;
};

#endif // __DEVICE_ET08_HPP__
