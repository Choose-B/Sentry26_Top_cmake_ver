#include "device_dm_motor.hpp"

#include "user_math.hpp"

#include "FreeRTOS.h" // IWYU pragma: keep
#include "task.h"

#include <string.h>


/* MIT 编码范围（发送）——与原工程 DMiaoMitControl 一致 */
static constexpr float MIT_P_MIN = -12.5f, MIT_P_MAX = 12.5f;
static constexpr float MIT_V_MIN = -30.0f, MIT_V_MAX = 30.0f;
static constexpr float MIT_KP_MIN = 0.0f, MIT_KP_MAX = 500.0f;
static constexpr float MIT_KD_MIN = 0.0f, MIT_KD_MAX = 5.0f;
static constexpr float MIT_T_MIN = -10.0f, MIT_T_MAX = 10.0f;

/* 反馈解码范围——与原工程 DMiao_CanUpdata 一致
 * TODO(原工程bug)：速度 / 力矩的解码范围（±45 / ±18）与发送范围（±30 / ±10）不一致，
 *                  以电机上位机里配置的 PMAX/VMAX/TMAX 为准，确认后两边统一。 */
static constexpr float FB_P_MIN = -12.5f, FB_P_MAX = 12.5f;
static constexpr float FB_V_MIN = -45.0f, FB_V_MAX = 45.0f;
static constexpr float FB_T_MIN = -18.0f, FB_T_MAX = 18.0f;


DeviceDmMotor::DeviceDmMotor(BspCan &can, const Config &config)
  : _can(can), _config(config), _feedback(), _online(30U)
{
  // 初值编码为"零位置、零速度、零增益、零力矩"，避免全 0 帧（解码为 -10 Nm）被误发
  mit_set(0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
}


Status DeviceDmMotor::init(void)
{
  CanRxNode *node = regist(_can, _config.rx_id, rx_callback, this);
  return (node != nullptr) ? Status::OK : Status::FULL;
}


Status DeviceDmMotor::enable(void)
{
  uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};
  return _can.send(_config.tx_id, data);
}


Status DeviceDmMotor::disable(void)
{
  uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD};
  return _can.send(_config.tx_id, data);
}


void DeviceDmMotor::mit_set(float position, float speed, float kp, float kd, float torque)
{
  const uint16_t i_position = static_cast<uint16_t>(float_to_uint(position, MIT_P_MIN, MIT_P_MAX, 16));
  const uint16_t i_speed    = static_cast<uint16_t>(float_to_uint(speed, MIT_V_MIN, MIT_V_MAX, 12));
  const uint16_t i_kp       = static_cast<uint16_t>(float_to_uint(kp, MIT_KP_MIN, MIT_KP_MAX, 12));
  const uint16_t i_kd       = static_cast<uint16_t>(float_to_uint(kd, MIT_KD_MIN, MIT_KD_MAX, 12));
  const uint16_t i_torque   = static_cast<uint16_t>(float_to_uint(torque, MIT_T_MIN, MIT_T_MAX, 12));

  uint8_t frame[8];
  frame[0] = static_cast<uint8_t>(i_position >> 8);
  frame[1] = static_cast<uint8_t>(i_position);
  frame[2] = static_cast<uint8_t>(i_speed >> 4);
  frame[3] = static_cast<uint8_t>(((i_speed & 0xFU) << 4) | (i_kp >> 8));
  frame[4] = static_cast<uint8_t>(i_kp);
  frame[5] = static_cast<uint8_t>(i_kd >> 4);
  frame[6] = static_cast<uint8_t>(((i_kd & 0xFU) << 4) | (i_torque >> 8));
  frame[7] = static_cast<uint8_t>(i_torque);

  taskENTER_CRITICAL();
  memcpy(_mit_frame, frame, sizeof(frame));
  taskEXIT_CRITICAL();
}


Status DeviceDmMotor::send_mit(void)
{
  uint8_t frame[8];
  taskENTER_CRITICAL();
  memcpy(frame, _mit_frame, sizeof(frame));
  taskEXIT_CRITICAL();
  return _can.send(_config.tx_id, frame);
}


DmMotorFeedback DeviceDmMotor::snapshot(void) const
{
  taskENTER_CRITICAL();
  const DmMotorFeedback copy = _feedback;
  taskEXIT_CRITICAL();
  return copy;
}


Status DeviceDmMotor::rx_callback(void *context, const CanRxMsg &rx)
{
  DeviceDmMotor *self = static_cast<DeviceDmMotor *>(context);
  if (self == nullptr || rx.header.DataLength != FDCAN_DLC_BYTES_8)
  {
    return Status::BAD_ARG;
  }
  const uint8_t *d = rx.data;

  const uint16_t i_position = static_cast<uint16_t>((d[2]) | (d[1] << 8));
  const uint16_t i_speed    = static_cast<uint16_t>(((d[4] | (d[3] << 8)) >> 4));
  const uint16_t i_torque   = static_cast<uint16_t>((d[5]) | ((d[4] & 0x0F) << 8));

  DmMotorFeedback fb;
  fb.error    = static_cast<uint8_t>(d[0] >> 4);
  fb.position = uint_to_float(i_position, FB_P_MIN, FB_P_MAX, 16);
  fb.velocity = uint_to_float(i_speed, FB_V_MIN, FB_V_MAX, 12);
  fb.torque   = uint_to_float(i_torque, FB_T_MIN, FB_T_MAX, 12);

  taskENTER_CRITICAL();
  self->_feedback = fb;
  taskEXIT_CRITICAL();
  self->_online.refresh_task();
  return Status::OK;
}
