/**
  ******************************************************************************
  * @file    mpu6500.h
  * @brief   MPU6500 / MPU6050 六轴 IMU 驱动接口
  ******************************************************************************
  */

#ifndef __MPU6500_H
#define __MPU6500_H

#include <stdint.h>
#include "main.h"
#include "app_config.h"

/* 一帧完整的六轴数据 */
typedef struct {
    int16_t accel[3];   /* 加速度 X/Y/Z */
    int16_t gyro[3];    /* 角速度 X/Y/Z */
} IMU_Data_t;

/* 初始化 MPU：唤醒 + 使能传感器
 * @retval 0=成功，非0=失败 */
uint8_t MPU_Init(void);

/* 读 WHO_AM_I 寄存器，用于自检
 * @retval 读到的器件 ID */
uint8_t MPU_ReadWhoAmI(void);

/* 读一帧六轴数据，填充到 *imu
 * @retval 0=成功，非0=失败 */
uint8_t MPU_ReadData(IMU_Data_t *imu);

#endif /* __MPU6500_H */
