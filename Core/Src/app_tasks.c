/**
  ******************************************************************************
  * @file    app_tasks.c
  * @brief   应用任务实现：采集、CAN 发送、LED 心跳（FreeRTOS）
  * @note    含错误处理：I2C 读重试、CAN 发送错误计数、队列满处理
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
extern IWDG_HandleTypeDef hiwdg;

/* ==================== 错误统计（供上电自检/监控使用） ==================== */
/* 注意：ErrorStat_t 已在 app_tasks.h 中定义，此处不再重复 typedef */

static ErrorStat_t g_errStat = {0};

/* 获取错误统计指针（供其他模块读取，比如自检） */
ErrorStat_t *GetErrorStat(void)
{
    return &g_errStat;
}

/* 打印错误统计（告警/自检用） */
static void PrintErrorStat(void)
{
    printf("[ERR] i2c_fail=%lu can_fail=%lu queue_full=%lu\r\n",
           (unsigned long)g_errStat.i2c_read_fail,
           (unsigned long)g_errStat.can_send_fail,
           (unsigned long)g_errStat.queue_full);
}

/* ---------- 任务1：采集任务（读 MPU -> 塞进队列） ---------- */
void TaskIMU(void *argument)
{
    IMU_Data_t imuData;
    uint8_t retry;      /* 重试计数 */
    static uint32_t lastErrReport = 0;   /* 上次告警时间（ms） */

    for (;;)
    {
        /* 读一帧六轴数据，失败重试最多 2 次（避免偶发抖动误报） */
        retry = 0;
        while (MPU_ReadData(&imuData) != 0)
        {
            retry++;
            g_errStat.i2c_read_fail++;
            if (retry >= 3)
            {
                /* 连续 3 次失败，判定为持续错误，每 5 秒告警一次 */
                if (HAL_GetTick() - lastErrReport > 5000)
                {
                    printf("[WARN] I2C read MPU failed %d times!\r\n", retry);
                    lastErrReport = HAL_GetTick();
                }
                break;
            }
            osDelay(2);   /* 间隔 2ms 再试 */
        }

        /* 只有成功读到数据才处理 */
        if (retry < 3)
        {
#if DEBUG_IMU_PRINT
            printf("AX=%6d AY=%6d AZ=%6d | GX=%6d GY=%6d GZ=%6d\r\n",
                   imuData.accel[0], imuData.accel[1], imuData.accel[2],
                   imuData.gyro[0], imuData.gyro[1], imuData.gyro[2]);
#endif
            /* 塞进消息队列；队列满则丢弃最旧一帧并计数 */
            if (osMessageQueuePut(imuQueueHandle, &imuData, 0, 0) != osOK)
            {
                g_errStat.queue_full++;
            }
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
    static uint32_t lastErrReport = 0;

    for (;;)
    {
        /* 阻塞等待队列数据 */
        if (osMessageQueueGet(imuQueueHandle, &imuData, NULL, 100) == osOK)
        {
            CAN_PackIMU(&imuData, canData);

            /* 发送失败则计数 + 告警（不阻塞任务） */
            if (CAN_SendFrame(CAN_ID_IMU_DATA, canData, 8) != 0)
            {
                g_errStat.can_send_fail++;
                if (HAL_GetTick() - lastErrReport > 5000)
                {
                    printf("[WARN] CAN send failed! total %lu\r\n",
                           (unsigned long)g_errStat.can_send_fail);
                    lastErrReport = HAL_GetTick();
                }
            }
        }
    }
}

/* ---------- 任务3：LED 心跳任务（兼喂看门狗） ---------- */
void TaskLED(void *argument)
{
    static uint32_t tick = 0;

    for (;;)
    {
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);

        /* 喂狗：只要心跳任务还在跑，就重置看门狗倒计时。
         * 超时 819ms > 喂狗间隔 500ms，安全。 */
        HAL_IWDG_Refresh(&hiwdg);

        /* 每 10 秒打印一次错误统计（健康监控） */
        if (++tick % 20 == 0)   /* 500ms * 20 = 10s */
        {
            PrintErrorStat();
        }

        osDelay(LED_TOGGLE_PERIOD_MS);
    }
}
