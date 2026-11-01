/**
 * @file brain.hpp
 * @brief 上位机通信：自瞄（USART2）+ 雷达导航（UART4），协议与原工程 brain.c（AUTOAIM_VERSION == 2）逐位一致
 *
 * @details 数据流：
 *            uart_rx_task：brain_vision_feed() / brain_lidar_feed() 分帧 → 入队（并刷新在线）；
 *            控制任务每拍开头：brain_apply_pending() 按顺序取出、解包（会改写云台目标角，与原工程在中断里改一致）；
 *            控制任务：brain_send_autoaim() 每 2 ms、brain_send_lidar() 每 4 ms。
 *          自瞄 RX（29 B）：'V''G' state yaw yaw_v yaw_a pitch pitch_v pitch_a 'E''N'（float32 小端，rad）
 *          自瞄 TX（31 B）：'G''V' Mode yaw yaw_gyro pitch pitch_gyro roll 22.0f 0 0 'E''N'
 *          雷达 RX（≥10 B）：0xAA type movemode vx(2) vy(2) .. .. stance
 *          雷达 TX（10 B）：0xBB game_time(2) HP(2) base_flag shoot_num<=50 lidar_target outpost 0xFF
 */

#ifndef __BRAIN_HPP__
#define __BRAIN_HPP__

#include "bsp_uart.hpp"
#include "device_dm_imu.hpp"
#include "device_et08.hpp"
#include "interboard.hpp"

#include <stddef.h>
#include <stdint.h>

class Holder;

/** @brief 下位机自瞄状态（原 Brain_Autoaim_mode） */
enum class AimState : uint8_t
{
  CRUISE = 0,
  LOCK   = 1,
  CHANGE = 2,
};

/** @brief 上位机模式（原 Brain_mode） */
enum : uint8_t
{
  BRAIN_MODE_EKF        = 1,
  BRAIN_MODE_SMALL_BUFF = 2,
  BRAIN_MODE_BIG_BUFF   = 3,
  BRAIN_MODE_CESIS      = 4,
  BRAIN_MODE_OUTPOST    = 5,
};

struct BrainAutoaim
{
  AimState mode;     ///< 下位机状态 Cruise / Lock（原 Autoaim.mode）
  uint8_t  Mode;     ///< 上位机模式 EKF / 打符 / 前哨（原 Autoaim.Mode）
  float    pitch, pitch_vel, pitch_acc; ///< 度
  float    yaw, yaw_vel, yaw_acc;       ///< 度
  uint8_t  is_fire;
  uint8_t  all_sense;
  uint16_t dislock_cnt;
};

struct BrainLidar
{
  uint8_t frame_type;
  uint8_t movemode;
  float   vx;
  float   vy;
  uint8_t outpost_flag;
  uint8_t stance;
};

struct Brain
{
  BrainAutoaim autoaim;
  BrainLidar   lidar;
};

/** @brief 创建帧队列（调度器启动前调用） */
Status brain_init(void);

/** @brief 视觉串口字节入口（uart_rx_task） */
void brain_vision_feed(const uint8_t *data, size_t len);

/** @brief 雷达串口字节入口（uart_rx_task） */
void brain_lidar_feed(const uint8_t *data, size_t len);

/** @brief 取出并解包所有待处理的视觉 / 雷达帧（控制任务每拍开头调用） */
void brain_apply_pending(Brain &brain, Holder &holder, const Et08Data &rc, const Referee &referee);

/** @brief 发自瞄帧（原 RobotToBrain_Autoaim） */
void brain_send_autoaim(BspUart<128> &uart, const Brain &brain, const DmImuData &imu);

/** @brief 发雷达帧（原 RobotToBrain_Lidar） */
void brain_send_lidar(BspUart<128> &uart, const Referee &referee);

#endif // __BRAIN_HPP__
