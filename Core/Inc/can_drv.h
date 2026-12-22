/**
  ******************************************************************************
  * @file    can_drv.h
  * @brief   CAN 驱动接口：过滤器配置、帧发送、协议打包
  ******************************************************************************
  */

#ifndef __CAN_DRV_H
#define __CAN_DRV_H

#include <stdint.h>
#include "main.h"
#include "app_config.h"
#include "mpu6500.h"

/* CAN 过滤器 + 回环模式 + 启动
 * @retval 0=成功，非0=失败 */
uint8_t CAN_ConfigLoopback(void);

/* 发送一帧标准 CAN 数据帧
 * @param stdId 标准帧 ID
 * @param data  数据指针
 * @param len   数据长度（0~8）
 * @retval 0=成功，非0=失败 */
uint8_t CAN_SendFrame(uint16_t stdId, uint8_t *data, uint8_t len);

/* 把 IMU 数据打包成 8 字节 CAN 数据（AX AY AZ GX，大端序）
 * @param imu  输入六轴数据
 * @param data 输出 8 字节 */
void CAN_PackIMU(const IMU_Data_t *imu, uint8_t *data);

/* 回环自测：发一帧收一帧对比，打印结果
 * @retval 0=测试通过，非0=失败 */
uint8_t CAN_LoopbackTest(void);

#endif /* __CAN_DRV_H */
