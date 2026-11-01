/**
 * @file device_dm_imu.hpp
 * @brief 达妙 IMU：配置命令走 CAN（BspCan::send），数据从串口收（9 字节包 [mst_id][8 字节 CAN 帧载荷]）
 *
 * @details 移植自原工程 DM_imu.c（DMIMU_ENABLE = 1 的分支）。
 *          数据流：uart_rx_task → feed() 分包解码（加速度 / 角速度 / 欧拉角 / 四元数）；
 *          imu_task 启动时调 run() 下发配置、calibrate() 做零偏标定（阻塞，只能在任务里调）。
 *          单位：gyro rad/s，欧拉角 度。
 */

#ifndef __DEVICE_DM_IMU_HPP__
#define __DEVICE_DM_IMU_HPP__

#include "bsp_can.hpp"
#include "frame_sync.hpp"
#include "status.hpp"

#include <stddef.h>
#include <stdint.h>

/** @brief 达妙 IMU 姿态数据（字段与原 DM_IMU_t.Attitude 一致） */
struct DmImuData
{
  float accel[3];
  float gyro[3];         ///< rad/s
  float roll;            ///< 度
  float pitch;           ///< 度
  float yaw;             ///< 度
  float yaw_total_angle; ///< 多圈 yaw（度）
  float q[4];
};

class DeviceDmImu
{
public:
  struct Config
  {
    uint8_t can_id; ///< IMU 设备 CAN ID（配置命令目标）
    uint8_t mst_id; ///< 主机 ID（数据包首字节）

    Config(uint8_t can_id = 0x01U, uint8_t mst_id = 0x11U) : can_id(can_id), mst_id(mst_id) {}
  };

  DeviceDmImu(BspCan &can, const Config &config);

  /** @brief 下发配置：CAN 口、1 Mbps、主动模式 1000 间隔（原 DM_IMU_Run；任务里调用） */
  void run(void);

  /**
   * @brief 零偏标定（原 DM_IMU_Calibration，阻塞数秒到数十秒；任务里调用）
   * @return true 标定成功
   */
  bool calibrate(void);

  /** @brief 送入串口字节（uart_rx_task 调用） */
  void feed(const uint8_t *data, size_t len);

  /** @brief 读取姿态快照（临界区拷贝） */
  DmImuData snapshot(void) const;

  /** @brief 最近一次收到数据的 tick（ms） */
  uint32_t last_tick(void) const { return _last_tick; }

  bool calibrated(void) const { return _init_flag; }

private:
  enum Reg : uint8_t
  {
    REBOOT_IMU    = 0,
    GYRO_CALI     = 7,
    CHANGE_COM    = 9,
    SET_DELAY     = 10,
    CHANGE_ACTIVE = 11,
    SET_BAUD      = 12,
  };

  void write_reg(uint8_t reg_id, uint32_t data);
  void handle_packet(const uint8_t *payload);

  static constexpr size_t PACKET_LEN = 9U;

  BspCan                   &_can;
  Config                    _config;
  uint8_t                   _header[1];
  FrameSync<PACKET_LEN, 1>  _sync;
  DmImuData                 _data;
  float                     _last_yaw;
  float                     _round;
  volatile uint32_t         _last_tick;
  volatile bool             _init_flag;
};

#endif // __DEVICE_DM_IMU_HPP__
