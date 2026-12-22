/**
  ******************************************************************************
  * @file    app_tasks.c
  * @brief   应用任务实现：采集、CAN 发送、LED 心跳（FreeRTOS）
  ******************************************************************************
  */

#include "app_tasks.h"
#include "app_config.h"
#include "mpu6500.h"
#include "can_drv.h"
#include "main.h"
#include <stdio.h>

/* 外部资源（main.c 中定义） */
extern osMessageQueueId_t imuQueueHandle;

/* ---------- 任务1：采集任务（读 MPU -> 塞进队列） ---------- */
void TaskIMU(void *argument)
{
    IMU_Data_t imuData;

    for (;;)
    {
        /* 读一帧六轴数据 */
        if (MPU_ReadData(&imuData) == 0)
        {
#if DEBUG_IMU_PRINT
            printf("AX=%6d AY=%6d AZ=%6d | GX=%6d GY=%6d GZ=%6d\r\n",
                   imuData.accel[0], imuData.accel[1], imuData.accel[2],
                   imuData.gyro[0], imuData.gyro[1], imuData.gyro[2]);
#endif
            /* 塞进消息队列（非阻塞，队列满丢弃最旧） */
            osMessageQueuePut(imuQueueHandle, &imuData, 0, 0);
        }

        /* 采集周期 */
        osDelay(IMU_SAMPLE_PERIOD_MS);
    }
}

/* ---------- 任务2：CAN 发送任务（从队列取数据 -> 发 CAN 帧） ---------- */
void TaskCAN(void *argument)
{
    IMU_Data_t imuData;
    uint8_t canData[8];

    for (;;)
    {
        /* 阻塞等待队列数据 */
        if (osMessageQueueGet(imuQueueHandle, &imuData, NULL, 100) == osOK)
        {
            CAN_PackIMU(&imuData, canData);
            CAN_SendFrame(CAN_ID_IMU_DATA, canData, 8);
        }
    }
}

/* ---------- 任务3：LED 心跳任务 ---------- */
void TaskLED(void *argument)
{
    for (;;)
    {
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
        osDelay(LED_TOGGLE_PERIOD_MS);
    }
}
