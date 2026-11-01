/**
 * @file device_mpu6050.hpp
 * @brief MPU6050（I2C）：读六轴（加速度 + 角速度），用 VQF 解算姿态四元数，给出大 yaw 的多圈角度
 *
 * @details 库里没有 I2C 驱动，这里直接用 HAL 阻塞式 I2C（只能在任务里调用）。
 *          init() 含零偏标定（最长约 12 s），之后 update() 每个采样周期（Config::sample_period_s）
 *          连读一次 ACCEL_OUT..GYRO_OUT（14 字节），把减去零偏的六轴数据送进 VQF（algorithm/vqf.hpp，
 *          六轴模式，带陀螺仪零偏在线估计），再按原工程的公式从四元数取 yaw / pitch / roll。
 *
 * @note 与原工程（只积分 gyro Z 的 IMUupdate）的差别：
 *       - 姿态由 VQF 融合三轴陀螺仪与加速度计得到，底盘倾斜时 yaw 仍是绕世界竖直轴的角度；
 *       - 送进 VQF 的角速度不加死区（死区会破坏零偏估计、吞掉慢速转动），漂移由 VQF 的零偏估计抑制；
 *       - VQF 按固定周期积分，update() 必须严格按 sample_period_s 调用（任务里用 vTaskDelayUntil）。
 *       对外的 gyro 仍按原工程处理（减零偏 + |原始值| < 30 置 0），yaw / pitch / roll 的符号与原公式一致。
 * @note 耗时：400 kHz I2C 读 14 字节约 0.4 ms，HAL 阻塞读在这段时间里占着 CPU（原工程只读 2 字节，约 0.12 ms）。
 */

#ifndef __DEVICE_MPU6050_HPP__
#define __DEVICE_MPU6050_HPP__

#include "stm32h7xx_hal.h" // IWYU pragma: keep

#ifdef HAL_I2C_MODULE_ENABLED

#include "status.hpp"
#include "vqf.hpp"

#include <stdint.h>

/** @brief MPU6050 对外数据（前 5 个字段与原 MPU6050_t 一致） */
struct Mpu6050Data
{
  float gyro[3];         ///< rad/s，减零偏后加原工程的死区（只有 gyro[2] 被业务使用）
  float yaw;             ///< 度（原公式：与绕 Z 轴右手方向相反）
  float pitch;           ///< 度
  float roll;            ///< 度
  float yaw_total_angle; ///< 多圈 yaw（度）
  float accel[3];        ///< m/s²
  float q[4];            ///< VQF 六轴姿态四元数 w / x / y / z（芯片系 → 世界系，世界 z 轴竖直向上，yaw 零点为上电时朝向）
};

class DeviceMpu6050
{
public:
  struct Config
  {
    I2C_HandleTypeDef *hi2c;
    uint16_t           address;         ///< 8 位地址（0x68 << 1 = 0xD0）
    float              sample_period_s; ///< update() 的调用周期（s），VQF 按它积分

    Config(I2C_HandleTypeDef *hi2c = nullptr, uint16_t address = 0xD0U, float sample_period_s = 0.001f)
      : hi2c(hi2c), address(address), sample_period_s(sample_period_s)
    {
    }
  };

  explicit DeviceMpu6050(const Config &config);

  /** @brief 寄存器初始化 + 零偏标定（阻塞，任务里调用）；WHO_AM_I 不对返回 NOT_SUPPORTED */
  Status init(void);

  /** @brief 读六轴并推进一次 VQF（任务里按 Config::sample_period_s 周期调用） */
  void update(void);

  /** @brief 读取数据快照（临界区拷贝） */
  Mpu6050Data snapshot(void) const;

  /** @brief 累计 I2C 读失败次数（失败的周期沿用上一帧六轴数据积分） */
  uint32_t read_error_count(void) const { return _read_err_cnt; }

private:
  Status write_byte(uint8_t reg, uint8_t value);
  Status read(uint8_t reg, uint8_t *data, uint16_t len);
  void   calibrate_offset(void);

  Config            _config;
  Mpu6050Data       _data;
  float             _gyro_offset[3];
  float             _g_norm;
  vqf_real_t        _last_gyr[3]; ///< 上一帧减零偏后的角速度（rad/s，VQF 输入）
  vqf_real_t        _last_acc[3]; ///< 上一帧加速度（m/s²，VQF 输入）
  float             _yaw_last;
  int8_t            _yaw_round;
  volatile uint32_t _read_err_cnt;
  VQF               _vqf;
};

#endif // HAL_I2C_MODULE_ENABLED
#endif // __DEVICE_MPU6050_HPP__
