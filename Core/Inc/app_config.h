/**
  ******************************************************************************
  * @file    app_config.h
  * @brief   全局配置：集中管理本项目所有魔数（引脚、地址、帧ID、周期等）
  * @note    工程化重构第一步：去魔数。改参数只改这里，不散落在代码各处。
  ******************************************************************************
  */

#ifndef __APP_CONFIG_H
#define __APP_CONFIG_H

/* ==================== MPU（MPU6500 / MPU6050） ==================== */
#define MPU_I2C_ADDR           (0x68u << 1)   /* 7位地址 0x68 左移一位成 8 位写地址 */

/* 寄存器地址 */
#define MPU_REG_WHO_AM_I       0x75u
#define MPU_REG_ACCEL_XOUT_H   0x3Bu          /* 加速度起始寄存器（连续 14 字节） */
#define MPU_REG_PWR_MGMT_1     0x6Bu
#define MPU_REG_PWR_MGMT_2     0x6Cu

/* WHO_AM_I 期望值（兼容 6500 和 6050） */
#define MPU_WHO_AM_I_6500      0x70u
#define MPU_WHO_AM_I_6050      0x68u

/* ==================== CAN ==================== */
#define CAN_ID_IMU_DATA        0x100u         /* IMU 姿态数据帧 ID */
#define CAN_ID_LOOPBACK_TEST   0x123u         /* 回环测试帧 ID */
#define CAN_BAUDRATE_K         500u           /* 波特率 500 kbps */

/* ==================== FreeRTOS 任务参数 ==================== */
#define IMU_QUEUE_SIZE         8u             /* 消息队列容量 */
#define IMU_SAMPLE_PERIOD_MS   20u            /* 采集周期 20ms（50Hz） */
#define LED_TOGGLE_PERIOD_MS   500u           /* LED 心跳周期 */

/* ==================== 调试打印开关 ==================== */
#define DEBUG_IMU_PRINT        1              /* 1=串口打印6轴数据，0=关闭 */

#endif /* __APP_CONFIG_H */
