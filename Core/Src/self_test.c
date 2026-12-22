/**
  ******************************************************************************
  * @file    self_test.c
  * @brief   上电自检实现：检测 MPU（WHO_AM_I）和 CAN（回环收发）
  ******************************************************************************
  */

#include "self_test.h"
#include "app_config.h"
#include "mpu6500.h"
#include "can_drv.h"
#include <stdio.h>

/* ---------- 执行上电自检 ---------- */
uint8_t SystemSelfCheck(void)
{
    uint8_t result = SELF_TEST_OK;

    /* 1. MPU 自检：读 WHO_AM_I */
    uint8_t whoami = MPU_ReadWhoAmI();
    if (whoami != MPU_WHO_AM_I_6500 && whoami != MPU_WHO_AM_I_6050)
    {
        result |= SELF_TEST_MPU_FAIL;
    }

    /* 2. CAN 自检：回环收发一帧对比 */
    if (CAN_ConfigLoopback() != 0)
    {
        result |= SELF_TEST_CAN_FAIL;
    }
    else if (CAN_LoopbackTest() != 0)
    {
        result |= SELF_TEST_CAN_FAIL;
    }

    return result;
}

/* ---------- 打印自检结果 ---------- */
void SelfCheck_PrintResult(uint8_t result)
{
    printf("===== System Self Check =====\r\n");
    printf("MPU : %s\r\n", (result & SELF_TEST_MPU_FAIL) ? "FAIL" : "OK");
    printf("CAN : %s\r\n", (result & SELF_TEST_CAN_FAIL) ? "FAIL" : "OK");

    if (result == SELF_TEST_OK)
    {
        printf(">>> Self Check OK, system ready <<<\r\n");
    }
    else
    {
        printf(">>> Self Check FAIL, please check hardware <<<\r\n");
    }
}
