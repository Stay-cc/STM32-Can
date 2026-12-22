/**
  ******************************************************************************
  * @file    app_tasks.h
  * @brief   应用任务接口：采集任务、CAN 发送任务、LED 心跳任务
  ******************************************************************************
  */

#ifndef __APP_TASKS_H
#define __APP_TASKS_H

#include "cmsis_os.h"

void TaskIMU(void *argument);      /* 采集任务 */
void TaskCAN(void *argument);      /* CAN 发送任务 */
void TaskLED(void *argument);      /* LED 心跳任务 */

#endif /* __APP_TASKS_H */
