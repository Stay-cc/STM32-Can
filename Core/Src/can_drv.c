/**
  ******************************************************************************
  * @file    can_drv.c
  * @brief   CAN 驱动实现：过滤器、回环、帧发送、协议打包、自测
  ******************************************************************************
  */

#include "can_drv.h"
#include <stdio.h>
#include <string.h>

/* 外部 CAN 句柄（main.c 中由 CubeMX 生成） */
extern CAN_HandleTypeDef hcan;

/* ---------- CAN 过滤器 + 回环模式 + 启动 ---------- */
uint8_t CAN_ConfigLoopback(void)
{
    CAN_FilterTypeDef sFilterConfig;

    /* 过滤器：不过滤任何 ID，全收（方便测试） */
    sFilterConfig.FilterBank = 0;
    sFilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;
    sFilterConfig.FilterScale = CAN_FILTERSCALE_32BIT;
    sFilterConfig.FilterIdHigh = 0x0000;
    sFilterConfig.FilterIdLow = 0x0000;
    sFilterConfig.FilterMaskIdHigh = 0x0000;
    sFilterConfig.FilterMaskIdLow = 0x0000;
    sFilterConfig.FilterFIFOAssignment = CAN_RX_FIFO0;
    sFilterConfig.FilterActivation = ENABLE;
    sFilterConfig.SlaveStartFilterBank = 14;

    if (HAL_CAN_ConfigFilter(&hcan, &sFilterConfig) != HAL_OK)
        return 1;

    /* 切到回环模式，自己发自己收，不需要外部总线 */
    hcan.Init.Mode = CAN_MODE_LOOPBACK;
    if (HAL_CAN_Init(&hcan) != HAL_OK)
        return 1;

    if (HAL_CAN_Start(&hcan) != HAL_OK)
        return 1;

    return 0;
}

/* ---------- 发送一帧标准 CAN 数据帧 ---------- */
uint8_t CAN_SendFrame(uint16_t stdId, uint8_t *data, uint8_t len)
{
    CAN_TxHeaderTypeDef TxHeader;
    uint32_t TxMailbox;

    if (data == NULL || len > 8)
        return 1;

    TxHeader.StdId = stdId;
    TxHeader.ExtId = 0;
    TxHeader.IDE = CAN_ID_STD;
    TxHeader.RTR = CAN_RTR_DATA;
    TxHeader.DLC = len;
    TxHeader.TransmitGlobalTime = DISABLE;

    if (HAL_CAN_AddTxMessage(&hcan, &TxHeader, data, &TxMailbox) != HAL_OK)
        return 1;

    return 0;
}

/* ---------- 打包 IMU 数据成 8 字节 CAN 数据 ---------- */
void CAN_PackIMU(const IMU_Data_t *imu, uint8_t *data)
{
    data[0] = (uint8_t)((imu->accel[0] >> 8) & 0xFF);  /* AX 高字节 */
    data[1] = (uint8_t)(imu->accel[0] & 0xFF);         /* AX 低字节 */
    data[2] = (uint8_t)((imu->accel[1] >> 8) & 0xFF);  /* AY 高字节 */
    data[3] = (uint8_t)(imu->accel[1] & 0xFF);         /* AY 低字节 */
    data[4] = (uint8_t)((imu->accel[2] >> 8) & 0xFF);  /* AZ 高字节 */
    data[5] = (uint8_t)(imu->accel[2] & 0xFF);         /* AZ 低字节 */
    data[6] = (uint8_t)((imu->gyro[0] >> 8) & 0xFF);   /* GX 高字节 */
    data[7] = (uint8_t)(imu->gyro[0] & 0xFF);          /* GX 低字节 */
}

/* ---------- 回环自测 ---------- */
uint8_t CAN_LoopbackTest(void)
{
    CAN_TxHeaderTypeDef TxHeader;
    CAN_RxHeaderTypeDef RxHeader;
    uint8_t txData[8] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88};
    uint8_t rxData[8] = {0};
    uint32_t TxMailbox;

    TxHeader.StdId = CAN_ID_LOOPBACK_TEST;
    TxHeader.ExtId = 0;
    TxHeader.IDE = CAN_ID_STD;
    TxHeader.RTR = CAN_RTR_DATA;
    TxHeader.DLC = 8;
    TxHeader.TransmitGlobalTime = DISABLE;

    if (HAL_CAN_AddTxMessage(&hcan, &TxHeader, txData, &TxMailbox) != HAL_OK)
    {
        printf("CAN 发送失败!\r\n");
        return 1;
    }

    HAL_Delay(10);

    if (HAL_CAN_GetRxMessage(&hcan, CAN_RX_FIFO0, &RxHeader, rxData) != HAL_OK)
    {
        printf("CAN 接收失败! (FIFO 空)\r\n");
        return 1;
    }

    printf("回环测试: 发送 ID=0x%03X, 收到 ID=0x%03X\r\n",
           (unsigned int)TxHeader.StdId, (unsigned int)RxHeader.StdId);
    printf("发送数据: %02X %02X %02X %02X %02X %02X %02X %02X\r\n",
           txData[0], txData[1], txData[2], txData[3],
           txData[4], txData[5], txData[6], txData[7]);
    printf("接收数据: %02X %02X %02X %02X %02X %02X %02X %02X\r\n",
           rxData[0], rxData[1], rxData[2], rxData[3],
           rxData[4], rxData[5], rxData[6], rxData[7]);

    if (memcmp(txData, rxData, 8) == 0 && TxHeader.StdId == RxHeader.StdId)
    {
        printf(">>> Loopback OK! CAN 配置和收发都正常 <<<\r\n");
        return 0;
    }
    else
    {
        printf(">>> Loopback FAIL! 收发数据不一致 <<<\r\n");
        return 1;
    }
}
