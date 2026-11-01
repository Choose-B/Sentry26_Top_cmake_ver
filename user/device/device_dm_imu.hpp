/**
 * @file device_dm_imu.hpp
 * @brief 达妙 IMU（DM-IMU-L1，固件 2.0.x）：经 CAN_2_UART 转换板接在 UART5 上；
 *        姿态不用 IMU 自己解算的结果，而是取它的六轴原始数据，在本机用 VQF 解算四元数与欧拉角
 *
 * @details 链路：IMU ←CAN→ 转换板（STM32F103，工程在 ../CAN_2_UART）←UART 500 kbps→ 本板 UART5。
 *          上行（数据）：转换板把 IMU 的每个 CAN 帧转成 9 字节 [mst_id][8 字节 CAN 帧载荷]，
 *          只转发加速度（1）与角速度（2），欧拉角 / 四元数在转换板上就丢了（本机不用，省串口带宽）。
 *          下行（命令）：write_reg() 发 9 字节 [can_id][0xCC][reg][1][0xDD][4 字节数据]，转换板校验后转成
 *          CAN ID = can_id 的标准帧发给 IMU。本机只在冷启动全 0 时发重启命令（见下方）。
 *          （转换板旧固件只转发角速度 + 欧拉角，所以原来收不到加速度。）
 *
 * @note 配置：本机运行时不给 IMU 改参数、不发校准命令。IMU 固件 2.0.x 的参数和零偏校准结果保存在 IMU 里、上电自动恢复，
 *       在达妙上位机（USB）里设一次并保存：通信类型 CAN、CAN 1 Mbps、从机 ID 0x98、主机 ID 0x99、上报间隔 1 ms、
 *       只开加速度 + 角速度输出，再做一次陀螺仪静置校准（安装方向 / 量程改过要重做）。
 * @note 冷启动全 0：实测（2026-11-01）IMU 整机断电重新上电后一直输出全 0 帧（三轴原始值 0x7FFF），与有没有发命令无关，
 *       连着上位机也一样；重启 IMU 一次就恢复。全 0 状态下 IMU 照样执行旧协议命令（SET_DELAY 生效并回应答
 *       [0xCC][reg][0xDD]），发旧协议 REBOOT_IMU（寄存器 0）后约 1 s 内恢复正常。所以 update() 里检测：
 *       连续 REVIVE_ZERO_MS 收到的加速度都无效，就经转换板发一次重启，之后每 REVIVE_HOLDOFF_MS 重试，次数看 reboot_count()。
 *       全 0 帧本身不送进 VQF（见下方"数据有效性"）。
 *
 * @details 移植自原工程 DM_imu.c（DMIMU_ENABLE = 1 的分支）。
 *          数据流：uart_rx_task → feed() 分包，只解码加速度 / 角速度（IMU 发来的欧拉角 / 四元数包直接丢弃）；
 *          dm_imu_task 每 Config::sample_period_s 调一次 update()：取最新六轴数据推进 VQF（六轴模式，带陀螺仪零偏在线估计），
 *          得到四元数，再按 Z-Y-X 分解出欧拉角；
 *          dm_imu_cali_task 启动时调 calibrate() 做静止 + 漂移检查（阻塞，只能在任务里调）。
 *          单位：gyro rad/s，accel m/s²，欧拉角 度。
 *
 * @note 上发间隔单位是 ms（手册：1 ～ 1000 ms）。原工程写 1000 以为是 1 kHz，实际是 1 Hz；应在上位机里设 1 ms。
 * @note 数据有效性：加速度模长 < 1 m/s² 视为无效帧（IMU 冷启动异常时发全 0），不送进 VQF。
 * @note 采样：IMU 主动上发的节奏与本机时钟不同步，update() 按固定周期对"最新一帧"做零阶保持采样后积分（与 MPU6050 读寄存器同理），
 *       所以 update() 必须严格按 sample_period_s 调用。
 * @note 降级：超过 STALE_MS 没收到新的角速度包就暂停积分（姿态保持不动），避免 IMU 掉线时拿旧角速度一直积分；
 *       角速度正常但加速度包没有 / 断了时只做陀螺仪积分（没有倾角修正与零偏估计，roll / pitch 会慢慢漂），
 *       当前处于哪种情况看 attitude_source()，各类包收到多少看 packet_count()。
 * @note 坐标：四元数是"IMU 本体系 → 世界系"的旋转（世界 z 轴竖直向上，yaw 零点为开始积分时的朝向）；欧拉角为
 *       Z-Y-X 分解（yaw 绕 z、pitch 绕 y、roll 绕 x，均按右手定则，与 gyro[2] / gyro[1] / gyro[0] 同号），范围与 IMU 原输出相同：
 *       yaw / roll ±180°，pitch ±90°。
 * @note 分辨率：协议里角速度是 16 位、±34.88 rad/s，1 LSB ≈ 0.061 °/s。积分依赖传感器噪声把量化误差抖平，
 *       剩下的常值偏差由 VQF 的零偏估计（静止时）吸收。
 */

#ifndef __DEVICE_DM_IMU_HPP__
#define __DEVICE_DM_IMU_HPP__

#include "bsp_uart.hpp"
#include "frame_sync.hpp"
#include "status.hpp"
#include "vqf.hpp"

#include <stddef.h>
#include <stdint.h>

/** @brief 达妙 IMU 数据（字段与原 DM_IMU_t.Attitude 一致；姿态字段由本机 VQF 解算） */
struct DmImuData
{
  float accel[3];        ///< m/s²（IMU 原始数据）
  float gyro[3];         ///< rad/s（IMU 原始数据）
  float roll;            ///< 度，VQF
  float pitch;           ///< 度，VQF
  float yaw;             ///< 度，VQF
  float yaw_total_angle; ///< 多圈 yaw（度）
  float q[4];            ///< VQF 六轴姿态四元数 w / x / y / z
};

class DeviceDmImu
{
public:
  struct Config
  {
    uint8_t can_id;          ///< IMU 设备 CAN ID（从机 ID，命令目标，转换板按它发 CAN 帧）
    uint8_t mst_id;          ///< 主机 ID（数据包首字节）
    float   sample_period_s; ///< update() 的调用周期（s），VQF 按它积分

    Config(uint8_t can_id = 0x01U, uint8_t mst_id = 0x11U, float sample_period_s = 0.001f)
      : can_id(can_id), mst_id(mst_id), sample_period_s(sample_period_s)
    {
    }
  };

  DeviceDmImu(BspUart<128> &uart, const Config &config);

  /**
   * @brief 启动检查（原 DM_IMU_Calibration 去掉 GYRO_CALI 的部分）：等数据有效 → 静止 1 s → VQF 重新积分 → 15 s yaw 漂移检测，
   *        最多约 3 次；阻塞数秒到数十秒，任务里调用。零偏校准本身在达妙上位机里做（见文件头）
   * @return true 检查通过
   */
  bool calibrate(void);

  /** @brief 送入串口字节（uart_rx_task 调用） */
  void feed(const uint8_t *data, size_t len);

  /** @brief 用最新六轴数据推进一次 VQF，刷新四元数与欧拉角（dm_imu_task 按 Config::sample_period_s 周期调用） */
  void update(void);

  /** @brief 姿态来源 */
  enum class AttitudeSource : uint8_t
  {
    NONE      = 0, ///< 没有新鲜的角速度包，姿态保持
    GYRO_ONLY = 1, ///< 只有角速度：纯陀螺仪积分
    SIX_AXIS  = 2, ///< 角速度 + 加速度：VQF 六轴
  };

  /** @brief 最近一次 update() 用的姿态来源 */
  AttitudeSource attitude_source(void) const { return _att_source; }

  /**
   * @brief 收到的某类数据包个数（调试用）
   * @param type 1 加速度 / 2 角速度 / 3 欧拉角（丢弃）/ 4 四元数（丢弃）；其他值返回首字节不认识的包数
   */
  uint32_t packet_count(uint8_t type) const { return _pkt_cnt[(type >= 1U && type <= 4U) ? type : 0U]; }

  /** @brief 请求在下一次 update() 时清空 VQF 状态（姿态回到当前倾角、yaw 归零，零偏估计清零）；任意任务可调 */
  void request_attitude_reset(void) { _reset_request = true; }

  /** @brief 读取快照（临界区拷贝） */
  DmImuData snapshot(void) const;

  /** @brief 最近一次收到数据的 tick（ms） */
  uint32_t last_tick(void) const { return _last_tick; }

  bool calibrated(void) const { return _init_flag; }

  /** @brief 因冷启动全 0 发过几次重启命令（调试用） */
  uint32_t reboot_count(void) const { return _reboot_cnt; }

private:
  static constexpr uint8_t REBOOT_IMU = 0U; ///< 旧协议寄存器 0：重启 IMU（固件 2.0.x 仍支持，2026-11-01 实测）

  /** @brief 经转换板给 IMU 写寄存器（不等待）；false = 串口发送队列满，没发出去 */
  bool write_reg(uint8_t reg_id, uint32_t data);
  /** @brief 冷启动全 0 检测：连续 REVIVE_ZERO_MS 只收到全 0 加速度就发重启，之后至少隔 REVIVE_HOLDOFF_MS 再判断（update() 里调） */
  void revive_poll(uint32_t now, bool acc_fresh, bool acc_ok);
  void handle_packet(const uint8_t *payload);

  static constexpr size_t   PACKET_LEN       = 9U;
  static constexpr uint32_t STALE_MS         = 100U; ///< 角速度 / 加速度包超过这么久没更新就视为断了
  static constexpr uint32_t REVIVE_ZERO_MS    = 500U;  ///< 连续这么久只收到全 0 加速度就发重启
  static constexpr uint32_t REVIVE_HOLDOFF_MS = 3000U; ///< 发完重启后至少等这么久再判断（IMU 重启 + 重新出数）

  BspUart<128>             &_uart;

  Config                    _config;
  uint8_t                   _header[1];
  FrameSync<PACKET_LEN, 1>  _sync;
  DmImuData                 _data;      ///< accel / gyro 由 feed() 写，其余由 update() 写，各自只在临界区里改自己的字段
  bool                      _has_acc;   ///< 收到过加速度包（临界区内读写）
  bool                      _has_gyro;  ///< 收到过角速度包（临界区内读写）
  uint32_t                  _acc_tick;  ///< 最近一次加速度包的 tick（临界区内读写）
  uint32_t                  _gyro_tick; ///< 最近一次角速度包的 tick（临界区内读写）
  volatile uint32_t         _pkt_cnt[5]; ///< [0] 不认识的包，[1..4] 各类型包个数
  uint8_t                   _last_unknown[8] = {}; ///< 调试：最近一个不认识的包（命令应答等）的 8 字节载荷
  volatile uint32_t         _last_unknown_tick = 0U;
  volatile AttitudeSource   _att_source;
  float                     _last_yaw;
  float                     _round;
  volatile uint32_t         _last_tick;
  volatile bool             _init_flag;
  volatile bool             _reset_request;
  uint32_t                  _zero_since  = 0U; ///< 这一段全 0 从什么时候开始（0 = 当前不是全 0）；只有 update() 读写
  uint32_t                  _last_reboot = 0U; ///< 最近一次发重启的时刻；只有 update() 读写
  volatile uint32_t         _reboot_cnt  = 0U; ///< 发过的重启命令数
  VQF                       _vqf;
};

#endif // __DEVICE_DM_IMU_HPP__
