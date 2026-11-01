/**
 * @file device_mpu6050.hpp
 * @brief MPU6050（I2C）：只读 gyro Z，积分出大 yaw 的多圈角度（原 mpu6050.c 的 MPU6050_Read + IMUupdate）
 *
 * @details 库里没有 I2C 驱动，这里直接用 HAL 阻塞式 I2C（只能在任务里调用）。
 *          init() 含零偏标定（最长约 12 s），之后 update() 每拍读一次 gyro Z 并积分。
 *          积分 dt 用 DWT 周期计数器测量（与原工程一致）。
 */

#ifndef __DEVICE_MPU6050_HPP__
#define __DEVICE_MPU6050_HPP__

#include "stm32h7xx_hal.h" // IWYU pragma: keep

#ifdef HAL_I2C_MODULE_ENABLED

#include "status.hpp"

#include <stdint.h>

/** @brief MPU6050 对外数据（字段与原 MPU6050_t 一致） */
struct Mpu6050Data
{
  float gyro[3];         ///< rad/s（只有 gyro[2] 有效，其余恒 0）
  float yaw;             ///< 度
  float pitch;           ///< 度
  float roll;            ///< 度
  float yaw_total_angle; ///< 多圈 yaw（度）
};

class DeviceMpu6050
{
public:
  struct Config
  {
    I2C_HandleTypeDef *hi2c;
    uint16_t           address; ///< 8 位地址（0x68 << 1 = 0xD0）

    Config(I2C_HandleTypeDef *hi2c = nullptr, uint16_t address = 0xD0U) : hi2c(hi2c), address(address) {}
  };

  explicit DeviceMpu6050(const Config &config);

  /** @brief 寄存器初始化 + 零偏标定（阻塞，任务里调用）；WHO_AM_I 不对返回 NOT_SUPPORTED */
  Status init(void);

  /** @brief 读 gyro Z 并积分一次（任务里周期调用） */
  void update(void);

  /** @brief 读取数据快照（临界区拷贝） */
  Mpu6050Data snapshot(void) const;

private:
  Status write_byte(uint8_t reg, uint8_t value);
  Status read(uint8_t reg, uint8_t *data, uint16_t len);
  void   calibrate_offset(void);
  float  dwt_delta_s(void);

  Config      _config;
  Mpu6050Data _data;
  float       _gyro_offset[3];
  float       _g_norm;
  float       _q[4];
  float       _yaw_last;
  int8_t      _yaw_round;
  uint32_t    _dwt_last;
};

#endif // HAL_I2C_MODULE_ENABLED
#endif // __DEVICE_MPU6050_HPP__
