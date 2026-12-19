/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
CAN_HandleTypeDef hcan;

I2C_HandleTypeDef hi2c2;

UART_HandleTypeDef huart1;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* USER CODE BEGIN PV */

/* 三个任务句柄 */
osThreadId_t taskIMUHandle;      /* 采集任务 */
osThreadId_t taskCANHandle;      /* CAN 发送任务 */
osThreadId_t taskLEDHandle;      /* LED 心跳任务 */

/* 消息队列：采集任务 -> CAN 发送任务 */
osMessageQueueId_t imuQueueHandle;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_I2C2_Init(void);
static void MX_CAN_Init(void);
void StartDefaultTask(void *argument);

/* USER CODE BEGIN PFP */
void TaskIMU(void *argument);      /* 采集任务函数 */
void TaskCAN(void *argument);      /* CAN 发送任务函数 */
void TaskLED(void *argument);      /* LED 心跳任务函数 */
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* ---------- printf 重定向到 USART1（调试打印的命根子） ---------- */
int fputc(int ch, FILE *f)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, 0xFFFF);
    return ch;
}

/* ---------- MPU6050 相关定义 ---------- */
#define MPU6050_ADDR      (0x68 << 1)   /* 7位地址0x68，左移1位成8位写地址 */
#define MPU6050_WHO_AM_I  0x75          /* 器件ID寄存器 */
#define MPU6050_ACCEL_XOUT_H 0x3B       /* 加速度起始寄存器（连续14字节） */
#define MPU6050_PWR_MGMT_1   0x6B       /* 电源管理寄存器 */
#define MPU6050_PWR_MGMT_2   0x6C

/* 原始数据缓存（6轴：加速度3轴 + 角速度3轴，各2字节） */
static int16_t accel[3];
static int16_t gyro[3];

/* I2C 读 MPU6050 单个寄存器 */
static uint8_t MPU6050_ReadReg(uint8_t reg)
{
    uint8_t val = 0;
    HAL_I2C_Mem_Read(&hi2c2, MPU6050_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, 100);
    return val;
}

/* I2C 写 MPU6050 单个寄存器 */
static void MPU6050_WriteReg(uint8_t reg, uint8_t val)
{
    HAL_I2C_Mem_Write(&hi2c2, MPU6050_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, 100);
}

/* 初始化 MPU6050：唤醒 + 设置量程 */
static void MPU6050_Init(void)
{
    MPU6050_WriteReg(MPU6050_PWR_MGMT_1, 0x00);  /* 退出休眠，唤醒 */
    HAL_Delay(100);
    MPU6050_WriteReg(MPU6050_PWR_MGMT_2, 0x00);  /* 打开所有传感器 */
    HAL_Delay(100);
}

/* 读取 6 轴原始数据 */
static void MPU6050_ReadAll(void)
{
    uint8_t buf[14];
    HAL_I2C_Mem_Read(&hi2c2, MPU6050_ADDR, MPU6050_ACCEL_XOUT_H,
                     I2C_MEMADD_SIZE_8BIT, buf, 14, 100);

    /* 高位在前，低位在后 */
    accel[0] = (int16_t)((buf[0] << 8) | buf[1]);   /* AX */
    accel[1] = (int16_t)((buf[2] << 8) | buf[3]);   /* AY */
    accel[2] = (int16_t)((buf[4] << 8) | buf[5]);   /* AZ */
    gyro[0]  = (int16_t)((buf[8]  << 8) | buf[9]);  /* GX */
    gyro[1]  = (int16_t)((buf[10] << 8) | buf[11]); /* GY */
    gyro[2]  = (int16_t)((buf[12] << 8) | buf[13]); /* GZ */
}

/* ---------- CAN 过滤器 + 回环模式配置 ---------- */
static void CAN_Config_Filter_Loopback(void)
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
    {
        Error_Handler();
    }

    /* 关键：把 CAN 切到「回环模式」，自己发自己收，不需要外部总线 */
    hcan.Init.Mode = CAN_MODE_LOOPBACK;
    if (HAL_CAN_Init(&hcan) != HAL_OK)
    {
        Error_Handler();
    }

    /* 启动 CAN */
    if (HAL_CAN_Start(&hcan) != HAL_OK)
    {
        Error_Handler();
    }
}

/* ---------- 把 MPU 数据打包成 CAN 帧并发送 ---------- */
/* 协议：ID=0x100，8字节 = AX(2) AY(2) AZ(2) GX(2)，高字节在前 */

/* 消息队列的数据结构：装一帧 6 轴数据 */
typedef struct {
    int16_t accel[3];
    int16_t gyro[3];
} IMU_Data_t;

/* 打包一帧 IMU 数据成 8 字节 CAN 数据（3轴加速度 + 1轴角速度） */
static void PackIMUtoCAN(const IMU_Data_t *imu, uint8_t *data)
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

/* 发送一帧 CAN 数据 */
static void CAN_SendFrame(uint16_t stdId, uint8_t *data, uint8_t len)
{
    CAN_TxHeaderTypeDef TxHeader;
    uint32_t TxMailbox;

    TxHeader.StdId = stdId;
    TxHeader.ExtId = 0;
    TxHeader.IDE = CAN_ID_STD;
    TxHeader.RTR = CAN_RTR_DATA;
    TxHeader.DLC = len;
    TxHeader.TransmitGlobalTime = DISABLE;

    HAL_CAN_AddTxMessage(&hcan, &TxHeader, data, &TxMailbox);
}

/* ---------- CAN 回环测试：发一帧，收回来对比 ---------- */
static void CAN_Loopback_Test(void)
{
    CAN_TxHeaderTypeDef TxHeader;
    CAN_RxHeaderTypeDef RxHeader;
    uint8_t txData[8] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88};
    uint8_t rxData[8] = {0};
    uint32_t TxMailbox;

    /* 组装发送帧：标准帧 ID=0x123，数据长度 8 字节 */
    TxHeader.StdId = 0x123;
    TxHeader.ExtId = 0;
    TxHeader.IDE = CAN_ID_STD;
    TxHeader.RTR = CAN_RTR_DATA;
    TxHeader.DLC = 8;
    TxHeader.TransmitGlobalTime = DISABLE;

    /* 发送 */
    if (HAL_CAN_AddTxMessage(&hcan, &TxHeader, txData, &TxMailbox) != HAL_OK)
    {
        printf("CAN 发送失败!\r\n");
        return;
    }

    /* 等待接收（回环模式下，发出去的会自己收回来） */
    HAL_Delay(10);

    if (HAL_CAN_GetRxMessage(&hcan, CAN_RX_FIFO0, &RxHeader, rxData) != HAL_OK)
    {
        printf("CAN 接收失败! (FIFO 空)\r\n");
        return;
    }

    /* 对比收发数据是否一致 */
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
    }
    else
    {
        printf(">>> Loopback FAIL! 收发数据不一致 <<<\r\n");
    }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_I2C2_Init();
  MX_CAN_Init();
  /* USER CODE BEGIN 2 */

  /* 初始化 MPU6050 */
  MPU6050_Init();

  /* WHO_AM_I 自检：MPU6050 读回 0x68，MPU6500 读回 0x70 */
  uint8_t whoami = MPU6050_ReadReg(MPU6050_WHO_AM_I);
  printf("\r\n===== IMU + CAN Node =====\r\n");
  printf("MPU WHO_AM_I = 0x%02X ", whoami);
  if (whoami == 0x68 || whoami == 0x70)
  {
      printf("(OK, I2C 通信正常)\r\n");
  }
  else
  {
      printf("(FAIL! 检查接线 SCL->PB10 SDA->PB11)\r\n");
  }
  printf("开始读取 6 轴数据...\r\n\r\n");

  /* 配置 CAN 过滤器 + 切回环模式 + 启动 */
  printf("===== CAN Loopback Test =====\r\n");
  CAN_Config_Filter_Loopback();

  /* 执行一次回环测试 */
  CAN_Loopback_Test();

  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* 创建消息队列：容量 8 个 IMU_Data_t */
  imuQueueHandle = osMessageQueueNew(8, sizeof(IMU_Data_t), NULL);
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  // defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* 创建三个任务 */
  taskIMUHandle = osThreadNew(TaskIMU, NULL, NULL);   /* 采集任务（默认优先级） */
  taskCANHandle = osThreadNew(TaskCAN, NULL, NULL);   /* CAN 发送任务 */
  taskLEDHandle = osThreadNew(TaskLED, NULL, NULL);   /* LED 心跳任务 */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief CAN Initialization Function
  * @param None
  * @retval None
  */
static void MX_CAN_Init(void)
{

  /* USER CODE BEGIN CAN_Init 0 */

  /* USER CODE END CAN_Init 0 */

  /* USER CODE BEGIN CAN_Init 1 */

  /* USER CODE END CAN_Init 1 */
  hcan.Instance = CAN1;
  hcan.Init.Prescaler = 9;
  hcan.Init.Mode = CAN_MODE_NORMAL;
  hcan.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan.Init.TimeSeg1 = CAN_BS1_6TQ;
  hcan.Init.TimeSeg2 = CAN_BS2_1TQ;
  hcan.Init.TimeTriggeredMode = DISABLE;
  hcan.Init.AutoBusOff = DISABLE;
  hcan.Init.AutoWakeUp = DISABLE;
  hcan.Init.AutoRetransmission = DISABLE;
  hcan.Init.ReceiveFifoLocked = DISABLE;
  hcan.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN_Init 2 */

  /* USER CODE END CAN_Init 2 */

}

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 400000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* ---------- 任务1：采集任务（读 MPU6500 -> 塞进队列） ---------- */
void TaskIMU(void *argument)
{
    IMU_Data_t imuData;

    for (;;)
    {
        /* 读 6 轴数据 */
        MPU6050_ReadAll();
        imuData.accel[0] = accel[0];
        imuData.accel[1] = accel[1];
        imuData.accel[2] = accel[2];
        imuData.gyro[0]  = gyro[0];
        imuData.gyro[1]  = gyro[1];
        imuData.gyro[2]  = gyro[2];

        /* 打印原始数据（调试用） */
        printf("AX=%6d AY=%6d AZ=%6d | GX=%6d GY=%6d GZ=%6d\r\n",
               accel[0], accel[1], accel[2], gyro[0], gyro[1], gyro[2]);

        /* 塞进消息队列（非阻塞） */
        osMessageQueuePut(imuQueueHandle, &imuData, 0, 0);

        /* 20ms 采集一次，即 50Hz */
        osDelay(20);
    }
}

/* ---------- 任务2：CAN 发送任务（从队列取数据 -> 发 CAN 帧） ---------- */
void TaskCAN(void *argument)
{
    IMU_Data_t imuData;
    uint8_t canData[8];

    for (;;)
    {
        /* 阻塞等待队列里有数据（最多等 100ms） */
        if (osMessageQueueGet(imuQueueHandle, &imuData, NULL, 100) == osOK)
        {
            /* 打包成 8 字节 CAN 数据 */
            PackIMUtoCAN(&imuData, canData);

            /* 发送 CAN 帧，ID=0x100 */
            CAN_SendFrame(0x100, canData, 8);
        }
    }
}

/* ---------- 任务3：LED 心跳任务（证明系统活着） ---------- */
void TaskLED(void *argument)
{
    for (;;)
    {
        HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
        osDelay(500);  /* 0.5 秒翻转一次 */
    }
}

/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN 5 */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END 5 */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM1 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM1)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
