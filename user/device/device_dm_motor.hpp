/**
 * @file device_dm_motor.hpp
 * @brief 达妙电机（MIT 模式）设备：反馈走库的 CanRxNode，控制帧直接 BspCan::send()
 *
 * @details 移植自原工程 DM_motor.c（只保留实际用到的 MIT 模式）。
 *          不用 CanTxNode：它会把 100 ms 未刷新的槽位清零，而 MIT 帧全 0 解码出来是 -10 Nm 力矩，
 *          所以控制帧由控制任务每拍显式发送（与原工程 DMiao_CanOutput 每拍发送一致）。
 *
 * 用法：
 *   DeviceDmMotor dm_pitch(bsp_can1, {0x06, 0x05});
 *   board_init(): configASSERT(dm_pitch.init() == Status::OK);   // system_start() 之前
 *   控制任务：dm_pitch.mit_set(0, 0, 0, 0, torque); dm_pitch.send_mit();
 */

#ifndef __DEVICE_DM_MOTOR_HPP__
#define __DEVICE_DM_MOTOR_HPP__

#include "bsp_can.hpp"
#include "can_rx_node.hpp"
#include "online_check.hpp"
#include "status.hpp"

#include <stdint.h>

/** @brief 达妙电机反馈（MIT 反馈帧解码结果） */
struct DmMotorFeedback
{
  uint8_t error;    ///< 状态 / 错误码（Data[0] 高 4 位）
  float   position; ///< 位置（rad）
  float   velocity; ///< 速度（rad/s）
  float   torque;   ///< 力矩（Nm）
};

class DeviceDmMotor
{
public:
  struct Config
  {
    uint16_t tx_id; ///< 控制帧 ID（电机 CAN ID）
    uint16_t rx_id; ///< 反馈帧 ID（Master ID）

    Config(uint16_t tx_id = 0x01U, uint16_t rx_id = 0x00U) : tx_id(tx_id), rx_id(rx_id) {}
  };

  DeviceDmMotor(BspCan &can, const Config &config);

  /** @brief 注册反馈节点（system_start() 之前调用） */
  Status init(void);

  /** @brief 发使能帧 FF×7 FC */
  Status enable(void);

  /** @brief 发失能帧 FF×7 FD */
  Status disable(void);

  /** @brief 编码 MIT 控制量到发送缓冲（不发送；原 DMiaoMitControl） */
  void mit_set(float position, float speed, float kp, float kd, float torque);

  /** @brief 发送当前 MIT 缓冲（原 DMiao_CanOutput） */
  Status send_mit(void);

  /** @brief 读取反馈快照（临界区拷贝） */
  DmMotorFeedback snapshot(void) const;

  const Online &online(void) const { return _online; }

private:
  static Status rx_callback(void *context, const CanRxMsg &rx);

  BspCan         &_can;
  Config          _config;
  uint8_t         _mit_frame[8];
  DmMotorFeedback _feedback;
  Online          _online;
};

#endif // __DEVICE_DM_MOTOR_HPP__
