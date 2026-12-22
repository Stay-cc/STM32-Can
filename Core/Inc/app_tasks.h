/**
  ******************************************************************************
  * @file    app_tasks.h
  * @brief   应用任务接口：采集任务、CAN 发送任务、LED 心跳任务
  ******************************************************************************
  */

#ifndef __APP_TASKS_H
#define __APP_TASKS_H

#include "cmsis_os.h"
#include <stdint.h>

/* 错误统计结构体 */
typedef struct {
    uint32_t i2c_read_fail;    /* I2C 读失败次数 */
    uint32_t can_send_fail;    /* CAN 发送失败次数 */
    uint32_t queue_full;       /* 消息队列满次数 */
} ErrorStat_t;

void TaskIMU(void *argument);      /* 采集任务 */
void TaskCAN(void *argument);      /* CAN 发送任务 */
void TaskLED(void *argument);      /* LED 心跳任务 */

/* 获取错误统计指针（供自检/监控模块读取） */
ErrorStat_t *GetErrorStat(void);

#endif /* __APP_TASKS_H */
