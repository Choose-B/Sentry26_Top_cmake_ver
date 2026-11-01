#include "board_cfg.hpp"

#include "robot_config.hpp"

#include "FreeRTOS.h" // IWYU pragma: keep (configASSERT)


/* ==================== 外设实例 ==================== */

/**
 * @brief CAN：句柄 + 名字（用于 RTOS 对象命名）
 * @note CubeMX：经典 CAN 1 Mbps、RX FIFO0（32 深）、1 个标准滤波器、FDCAN 中断 0。
 */
BspCan bsp_can1({&hfdcan1, "CAN1"});
BspCan bsp_can2({&hfdcan2, "CAN2"});

/**
 * @brief 串口：句柄 + 是否启用发送 + 波特率（必须与 CubeMX 一致）
 * @note 必须放进 .dma_buffer（实例里就是 DMA 收发缓冲，H7 的 DMA1 / DMA2 访问不到 DTCM）。
 */
__attribute__((section(".dma_buffer"))) BspUart<128> bsp_uart_rc({&huart1, false, 100000U});
__attribute__((section(".dma_buffer"))) BspUart<128> bsp_uart_vision({&huart2, true, 500000U});
__attribute__((section(".dma_buffer"))) BspUart<128> bsp_uart_lidar({&huart4, true, 500000U});
__attribute__((section(".dma_buffer"))) BspUart<128> bsp_uart_dmimu({&huart5, true, 500000U});
__attribute__((section(".dma_buffer"))) BspUart<128> bsp_uart_debug({&huart7, true, 1152000U});


/* ==================== 设备实例 ==================== */

// 零位换算在业务里按原工程编码器公式做（offset 4085），这里不给库传偏移
DjiMotor<Motor6020> motor_yaw_s(bsp_can1, 1U);
DjiMotor<Motor2006> motor_loader(bsp_can1, 3U);
DjiMotor<Motor3508> motor_fric_l(bsp_can1, 1U);
DjiMotor<Motor3508> motor_fric_r(bsp_can1, 2U);
DeviceDmMotor       motor_pitch(bsp_can1, {0x06U, 0x05U});

// 两个 IMU 的姿态都由本机 VQF 解算，第三个参数是 update() 的调用周期（imu_task / dm_imu_task 按 CTRL_PERIOD_MS 跑）
static constexpr float IMU_SAMPLE_PERIOD_S = CTRL_PERIOD_MS * 0.001f;

DeviceEt08    et08(RC_TIMEOUT_MS);
DeviceDmImu   dm_imu(bsp_uart_dmimu, {0x98U, 0x99U, IMU_SAMPLE_PERIOD_S}); // 经 CAN_2_UART 转换板接 UART5
DeviceMpu6050 mpu6050({&hi2c2, 0xD0U, IMU_SAMPLE_PERIOD_S});


/* ==================== 初始化 ==================== */

void board_init(void)
{
  // 每条 init() 单独一行断言：失败就地停机，fault_record 记下的行号直接指出是哪一路没起来
  configASSERT(bsp_can1.init() == Status::OK);
  configASSERT(bsp_can2.init() == Status::OK);
  configASSERT(bsp_uart_rc.init() == Status::OK);
  configASSERT(bsp_uart_vision.init() == Status::OK);
  configASSERT(bsp_uart_lidar.init() == Status::OK);
  configASSERT(bsp_uart_dmimu.init() == Status::OK);
  configASSERT(bsp_uart_debug.init() == Status::OK);

  // CAN 设备：注册收发节点（必须在 system_start() 之前）
  configASSERT(motor_yaw_s.init() == Status::OK);
  configASSERT(motor_loader.init() == Status::OK);
  configASSERT(motor_fric_l.init() == Status::OK);
  configASSERT(motor_fric_r.init() == Status::OK);
  configASSERT(motor_pitch.init() == Status::OK);
  // MPU6050 / 达妙 IMU 的初始化含阻塞延时与标定，放在 imu 任务里做
}
