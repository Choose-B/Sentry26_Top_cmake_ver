#include "device_et08.hpp"

#include "FreeRTOS.h" // IWYU pragma: keep
#include "task.h"


const uint8_t DeviceEt08::HEADER[1] = {0x0F};


DeviceEt08::DeviceEt08(uint16_t timeout_ms) : _sync(HEADER), _data(), _online(timeout_ms)
{
  // 原 ET08Init()
  _data.ch0 = 1024;
  _data.ch1 = 1024;
  _data.ch2 = 1024;
  _data.ch3 = 1024;
  _data.sA  = 0;
  _data.s1  = 3;
  _data.s2  = 3;
  _data.sD  = 0;
}


void DeviceEt08::feed(const uint8_t *data, size_t len)
{
  for (size_t i = 0; i < len; ++i)
  {
    if (_sync.push(data[i]))
    {
      unpack(_sync.frame());
    }
  }
}


void DeviceEt08::unpack(const uint8_t *buf)
{
  // 原 ET08_DataUnpack：只校验帧头 0x0F
  Et08Data d;
  taskENTER_CRITICAL();
  d = _data; // 开关值不认识时保持旧值
  taskEXIT_CRITICAL();

  d.ch0 = static_cast<uint16_t>((buf[1] >> 0 | (buf[2] << 8)) & 0x07FF);
  d.ch1 = static_cast<uint16_t>(((buf[2] >> 3) | (buf[3] << 5)) & 0x07FF);
  d.ch2 = static_cast<uint16_t>(((buf[3] >> 6) | (buf[4] << 2) | (buf[5] << 10)) & 0x07FF);
  d.ch3 = static_cast<uint16_t>(((buf[5] >> 1) | (buf[6] << 7)) & 0x07FF);
  // 原代码把 11 位通道值存进 uint8_t（截断高 3 位），照搬
  const uint8_t SA = static_cast<uint8_t>(((buf[7] >> 7) | (buf[8] << 1) | (buf[9] << 9)) & 0x7FF);
  const uint8_t SB = static_cast<uint8_t>(((buf[9] >> 2) | (buf[10] << 6)) & 0x7FF);
  const uint8_t SC = static_cast<uint8_t>(((buf[10] >> 5) | (buf[11] << 3)) & 0x7FF);

  // 摇杆死区
  if ((d.ch0 > 990) && (d.ch0 < 1050))
  {
    d.ch0 = 1024;
  }
  if ((d.ch1 > 990) && (d.ch1 < 1050))
  {
    d.ch1 = 1024;
  }
  if ((d.ch2 > 990) && (d.ch2 < 1050))
  {
    d.ch2 = 1024;
  }
  if ((d.ch3 > 990) && (d.ch3 < 1050))
  {
    d.ch3 = 1024;
  }

  if (SB == 0)
  {
    d.s1 = 3;
  }
  else if (SB == 158)
  {
    d.s1 = 2;
  }
  else if (SB == 97)
  {
    d.s1 = 1;
  }

  if (SC == 0)
  {
    d.s2 = 3;
  }
  else if (SC == 158)
  {
    d.s2 = 2;
  }
  else if (SC == 97)
  {
    d.s2 = 1;
  }

  if (SA == 158)
  {
    d.sA = 0;
  }
  else if (SA == 97)
  {
    d.sA = 1;
  }

  taskENTER_CRITICAL();
  _data = d;
  taskEXIT_CRITICAL();
  _online.refresh_task();
}


Et08Data DeviceEt08::snapshot(void) const
{
  taskENTER_CRITICAL();
  const Et08Data copy = _data;
  taskEXIT_CRITICAL();
  return copy;
}


bool DeviceEt08::receiver_online(void) const
{
  return _online.isOnline() == Status::OK;
}
