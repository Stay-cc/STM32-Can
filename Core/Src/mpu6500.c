/**
  ******************************************************************************
  * @file    mpu6500.c
  * @brief   MPU6500 / MPU6050 六轴 IMU 驱动实现（I2C）
  ******************************************************************************
  */

#include "mpu6500.h"

/* 外部 I2C 句柄（main.c 中由 CubeMX 生成） */
extern I2C_HandleTypeDef hi2c2;

/* ---------- I2C 读单个寄存器 ---------- */
static uint8_t MPU_ReadReg(uint8_t reg)
{
    uint8_t val = 0;
    if (HAL_I2C_Mem_Read(&hi2c2, MPU_I2C_ADDR, reg,
                         I2C_MEMADD_SIZE_8BIT, &val, 1, 100) != HAL_OK)
    {
        return 0xFF;   /* 读失败返回无效值 */
    }
    return val;
}

/* ---------- I2C 写单个寄存器 ---------- */
static uint8_t MPU_WriteReg(uint8_t reg, uint8_t val)
{
    if (HAL_I2C_Mem_Write(&hi2c2, MPU_I2C_ADDR, reg,
                          I2C_MEMADD_SIZE_8BIT, &val, 1, 100) != HAL_OK)
    {
        return 1;      /* 写失败 */
    }
    return 0;
}

/* ---------- 初始化 MPU：唤醒 + 使能传感器 ---------- */
uint8_t MPU_Init(void)
{
    if (MPU_WriteReg(MPU_REG_PWR_MGMT_1, 0x00) != 0)   /* 退出休眠 */
        return 1;
    HAL_Delay(100);

    if (MPU_WriteReg(MPU_REG_PWR_MGMT_2, 0x00) != 0)   /* 打开所有传感器 */
        return 1;
    HAL_Delay(100);

    return 0;
}

/* ---------- 读 WHO_AM_I 寄存器 ---------- */
uint8_t MPU_ReadWhoAmI(void)
{
    return MPU_ReadReg(MPU_REG_WHO_AM_I);
}

/* ---------- 读一帧六轴数据 ---------- */
uint8_t MPU_ReadData(IMU_Data_t *imu)
{
    uint8_t buf[14];

    if (imu == NULL)
        return 1;

    if (HAL_I2C_Mem_Read(&hi2c2, MPU_I2C_ADDR, MPU_REG_ACCEL_XOUT_H,
                         I2C_MEMADD_SIZE_8BIT, buf, 14, 100) != HAL_OK)
    {
        return 1;
    }

    /* 大端序：高字节在前 */
    imu->accel[0] = (int16_t)((buf[0]  << 8) | buf[1]);   /* AX */
    imu->accel[1] = (int16_t)((buf[2]  << 8) | buf[3]);   /* AY */
    imu->accel[2] = (int16_t)((buf[4]  << 8) | buf[5]);   /* AZ */
    imu->gyro[0]  = (int16_t)((buf[8]  << 8) | buf[9]);   /* GX */
    imu->gyro[1]  = (int16_t)((buf[10] << 8) | buf[11]);  /* GY */
    imu->gyro[2]  = (int16_t)((buf[12] << 8) | buf[13]);  /* GZ */

    return 0;
}
