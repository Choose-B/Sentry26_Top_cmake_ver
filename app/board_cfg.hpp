/**
 * @file board_cfg.hpp
 * @brief Top 板（云台板，STM32H750VBT6）板级实例：外设、电机、传感器
 *
 * @details board_init() 在 system_init() 之后、system_start() 之前调用（见 app_main.cpp）。
 *          外设对应关系（与原 Keil 工程一致）：
 *            FDCAN1 1 Mbps：GM6020 小 yaw（0x205）、M2006 拨盘（0x203）、M3508 摩擦轮（0x201 / 0x202，恒发 0）、达妙 pitch（0x06 / 0x05）
 *            FDCAN2 1 Mbps：上下板通信（0x101~0x103 / 0x105~0x106）、达妙 IMU 配置命令（0x98）
 *            USART1 100 k 8E1：ET08 接收机（只收）
 *            USART2 500 k：自瞄上位机
 *            UART4  500 k：雷达导航上位机
 *            UART5  500 k：达妙 IMU 数据（9 字节包）
 *            UART7  1.152 M：调试打印（Vofa）
 *            I2C2   400 k：MPU6050（大 yaw 角速度）
 */

#ifndef __BOARD_CFG_HPP__
#define __BOARD_CFG_HPP__

#include "fdcan.h" // IWYU pragma: keep（hfdcan1 / hfdcan2）
#include "i2c.h"   // IWYU pragma: keep（hi2c2）
#include "main.h"  // IWYU pragma: keep（引脚宏）
#include "usart.h" // IWYU pragma: keep（huartX）

#include "bsp_can.hpp"
#include "bsp_uart.hpp"
#include "dji_motor.hpp"

#include "device_dm_imu.hpp"
#include "device_dm_motor.hpp"
#include "device_et08.hpp"
#include "device_mpu6050.hpp"


/* ==================== 函数声明 ==================== */

/** @brief 板级初始化：各实例 init()（实例在 init() 时登记进库的登记表 / 注册 CAN 节点） */
void board_init(void);


/* ==================== 外设实例 ==================== */

extern BspCan bsp_can1; ///< CAN1：云台 / 发射电机
extern BspCan bsp_can2; ///< CAN2：上下板通信、达妙 IMU 配置

extern BspUart<128> bsp_uart_rc;     ///< USART1：ET08
extern BspUart<128> bsp_uart_vision; ///< USART2：自瞄
extern BspUart<128> bsp_uart_lidar;  ///< UART4：雷达
extern BspUart<128> bsp_uart_dmimu;  ///< UART5：达妙 IMU（经 CAN_2_UART 转换板；收数据，冷启动全 0 时发重启命令）
extern BspUart<128> bsp_uart_debug;  ///< UART7：调试打印


/* ==================== 设备实例 ==================== */

extern DjiMotor<Motor6020> motor_yaw_s;  ///< 小 yaw GM6020（ID 1 → 反馈 0x205，控制 0x1FF 槽 0）
extern DjiMotor<Motor2006> motor_loader; ///< 拨盘 M2006（ID 3 → 反馈 0x203，控制 0x200 槽 2）
extern DjiMotor<Motor3508> motor_fric_l; ///< 摩擦轮 M3508（ID 1）
extern DjiMotor<Motor3508> motor_fric_r; ///< 摩擦轮 M3508（ID 2）
extern DeviceDmMotor       motor_pitch;  ///< pitch 达妙电机（MIT，控制 0x06 / 反馈 0x05）

extern DeviceEt08    et08;    ///< ET08 遥控
extern DeviceDmImu   dm_imu;  ///< 达妙 IMU（小云台姿态，只取六轴数据，本机 VQF 解算）
extern DeviceMpu6050 mpu6050; ///< MPU6050（大 yaw 角速度 / 姿态，本机 VQF 解算）

#endif // __BOARD_CFG_HPP__
