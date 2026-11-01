/**
 * @file frame_sync.hpp
 * @brief 定长帧同步器：从 BspUart::receive() 拉到的字节流里按帧头 + 定长切出完整帧
 *
 * @details 原工程靠串口 IDLE 中断分帧（一次 IDLE = 一帧）；库的 BspUart 只给字节流，
 *          这里用"帧头匹配 + 固定长度"重新分帧。帧尾 / 内容校验由调用方做。
 *          失配时从当前字节重新找帧头，偶发错位会在下一帧自动恢复。
 */

#ifndef __FRAME_SYNC_HPP__
#define __FRAME_SYNC_HPP__

#include <stddef.h>
#include <stdint.h>

template <size_t LEN, size_t HEADER_LEN>
class FrameSync
{
public:
  explicit FrameSync(const uint8_t (&header)[HEADER_LEN]) : _count(0U)
  {
    for (size_t i = 0; i < HEADER_LEN; ++i)
    {
      _header[i] = header[i];
    }
  }

  /**
   * @brief 送入一个字节
   * @return true 表示刚好凑满一帧，可用 frame() 取出（下一次 push 之前有效）
   */
  bool push(uint8_t byte)
  {
    if (_count < HEADER_LEN && byte != _header[_count])
    {
      // 帧头失配：从这个字节重新开始找
      _count = 0U;
      if (byte != _header[0])
      {
        return false;
      }
    }
    _buffer[_count++] = byte;
    if (_count >= LEN)
    {
      _count = 0U;
      return true;
    }
    return false;
  }

  const uint8_t *frame(void) const { return _buffer; }

  static constexpr size_t length(void) { return LEN; }

private:
  uint8_t _header[HEADER_LEN];
  uint8_t _buffer[LEN];
  size_t  _count;
};

#endif // __FRAME_SYNC_HPP__
