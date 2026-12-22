/**
  ******************************************************************************
  * @file    self_test.h
  * @brief   上电自检接口：启动时检测关键外设（MPU、CAN）是否正常
  ******************************************************************************
  */

#ifndef __SELF_TEST_H
#define __SELF_TEST_H

#include <stdint.h>

/* 自检结果位标志（可组合，0 = 全部通过） */
#define SELF_TEST_OK            0x00u   /* 全部通过 */
#define SELF_TEST_MPU_FAIL      0x01u   /* MPU 自检失败 */
#define SELF_TEST_CAN_FAIL      0x02u   /* CAN 自检失败 */

/* 执行上电自检
 * @retval 返回自检结果位标志（SELF_TEST_OK = 全部通过） */
uint8_t SystemSelfCheck(void);

/* 打印自检结果（人可读） */
void SelfCheck_PrintResult(uint8_t result);

#endif /* __SELF_TEST_H */
