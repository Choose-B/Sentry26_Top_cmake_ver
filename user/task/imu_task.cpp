#include "imu_task.hpp"

#include "board_cfg.hpp"
#include "robot_config.hpp"

#include "status.hpp"

#include "FreeRTOS.h" // IWYU pragma: keep
#include "task.h"


static volatile bool   mpu_ready       = false;
volatile Status        mpu6050_status  = Status::NOT_INIT; ///< GDB 观察：MPU6050 初始化结果
volatile bool          dm_imu_cali_ok  = false;            ///< GDB 观察：达妙 IMU 启动检查结果


void imu_wait_mpu_ready(void)
{
  while (!mpu_ready)
  {
    vTaskDelay(pdMS_TO_TICKS(10U));
  }
}


void imu_task(void *argument)
{
  (void)argument;
  SysFlagWaitRunning();

  // 原工程忽略 MPU6050_Init 的返回值（WHO_AM_I 不对时零偏为 0 照常读），这里同样不停机，只记录
  mpu6050_status = mpu6050.init();
  mpu_ready      = true;

  TickType_t wake = xTaskGetTickCount();
  for (;;)
  {
    mpu6050.update();
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(CTRL_PERIOD_MS));
  }
}


void dm_imu_task(void *argument)
{
  (void)argument;
  SysFlagWaitRunning();

  TickType_t wake = xTaskGetTickCount();
  for (;;)
  {
    dm_imu.update();
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(CTRL_PERIOD_MS));
  }
}


void dm_imu_cali_task(void *argument)
{
  (void)argument;
  SysFlagWaitRunning();
  imu_wait_mpu_ready();

  // IMU 参数在上位机里设好并保存，本机不在运行时配置（见 device_dm_imu.hpp）；检查结果只供观察
  dm_imu_cali_ok = dm_imu.calibrate();

  vTaskDelete(NULL);
}
