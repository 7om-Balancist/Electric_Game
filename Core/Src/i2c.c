/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    i2c.c
  * @brief   This file provides code for the configuration
  *          of the I2C instances.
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
#include "i2c.h"

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

I2C_HandleTypeDef hi2c1;
DMA_HandleTypeDef hdma_i2c1_tx;

/* I2C1 init function */
void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

void HAL_I2C_MspInit(I2C_HandleTypeDef* i2cHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(i2cHandle->Instance==I2C1)
  {
  /* USER CODE BEGIN I2C1_MspInit 0 */

  /* USER CODE END I2C1_MspInit 0 */

    __HAL_RCC_GPIOB_CLK_ENABLE();
    /**I2C1 GPIO Configuration
    PB6     ------> I2C1_SCL
    PB7     ------> I2C1_SDA
    */
    GPIO_InitStruct.Pin = GPIO_PIN_6|GPIO_PIN_7;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF4_I2C1;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* I2C1 clock enable */
    __HAL_RCC_I2C1_CLK_ENABLE();

  /* USER CODE BEGIN I2C1_MspInit 1 */

  /*
   * I2C1_TX 走 DMA，挂在 DMA1_Stream1 / Channel 1 上
   * （F407 的 I2C1_TX 固定用这个流和通道，不能随便换）。
   *
   * 为什么要用 DMA：屏幕一帧最多 1048 字节，用 HAL_I2C_Master_Transmit
   * 阻塞发送，100kHz 下光传输就是 95ms，加上出错时每次 25ms 的内部超时，
   * 主循环被拖到几百毫秒，蓝牙的循环 DMA 缓冲直接被覆盖 -> 通信失联。
   * 换成 DMA 之后主循环只负责发起和收尾。
   */
  __HAL_RCC_DMA1_CLK_ENABLE();

  hdma_i2c1_tx.Instance = DMA1_Stream1;
  hdma_i2c1_tx.Init.Channel = DMA_CHANNEL_1;
  hdma_i2c1_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
  hdma_i2c1_tx.Init.PeriphInc = DMA_PINC_DISABLE;
  hdma_i2c1_tx.Init.MemInc = DMA_MINC_ENABLE;
  hdma_i2c1_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  hdma_i2c1_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  hdma_i2c1_tx.Init.Mode = DMA_NORMAL;
  hdma_i2c1_tx.Init.Priority = DMA_PRIORITY_LOW;
  hdma_i2c1_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
  if (HAL_DMA_Init(&hdma_i2c1_tx) != HAL_OK)
  {
    Error_Handler();
  }

  __HAL_LINKDMA(i2cHandle, hdmatx, hdma_i2c1_tx);

  /* DMA1_Stream1 中断：DMA 传输结束后要进 UART/I2C 的 EV 中断收尾 */
  HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);

  HAL_NVIC_SetPriority(I2C1_EV_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(I2C1_EV_IRQn);
  HAL_NVIC_SetPriority(I2C1_ER_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(I2C1_ER_IRQn);

  /* USER CODE END I2C1_MspInit 1 */
  }
}

void HAL_I2C_MspDeInit(I2C_HandleTypeDef* i2cHandle)
{

  if(i2cHandle->Instance==I2C1)
  {
  /* USER CODE BEGIN I2C1_MspDeInit 0 */

  /* USER CODE END I2C1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_I2C1_CLK_DISABLE();

    /**I2C1 GPIO Configuration
    PB6     ------> I2C1_SCL
    PB7     ------> I2C1_SDA
    */
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_6);

    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_7);

  /* USER CODE BEGIN I2C1_MspDeInit 1 */

  /* USER CODE END I2C1_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

#include "ssd1306.h"

/* 总线上拽死时最多打多少个 SCL 脉冲：9 个足够把一字节 + ACK 位移完 */
#define I2C_RECOVER_CLOCKS   9u

static void i2c_delay_us(uint32_t us)
{
  /*
   * 用一个不会溢出的空转循环做几十微秒延时。
   * 100kHz 标准模式要求 SCL 高电平 >= 4.0us、低电平 >= 4.7us，
   * 这里取 10us，留足余量，对从机没有副作用。
   *
   * 注意：不需要写 volatile 变量，但循环体必须让编译器无法优化掉。
   */
  volatile uint32_t n = us * 28u;   /* 168MHz 下约 28 个空转 ≈ 1us，量级对即可 */
  while (n-- > 0u)
  {
  }
}

bool I2C1_BusRecover(void)
{
  GPIO_InitTypeDef gpio = {0};
  uint32_t i;
  bool sda_free;
  bool ok;

  /* 1. 停掉外设，释放引脚 */
  (void)HAL_I2C_DeInit(&hi2c1);

  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* 2. 两个引脚切成开漏输出，初始输出高（靠外部上拉保持高电平） */
  gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
  gpio.Mode = GPIO_MODE_OUTPUT_OD;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(GPIOB, &gpio);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_SET);
  i2c_delay_us(10u);

  /* 3. 打时钟脉冲，直到 SDA 被从机放开 */
  sda_free = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) == GPIO_PIN_SET);
  for (i = 0u; (i < I2C_RECOVER_CLOCKS) && !sda_free; i++)
  {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
    i2c_delay_us(10u);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
    i2c_delay_us(10u);
    sda_free = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) == GPIO_PIN_SET);
  }

  /*
   * 4. 补一个手动 STOP：SCL 低 -> SDA 高 -> SCL 高。
   *    从机看到这个时序才会把内部状态机复位回空闲。
   */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
  i2c_delay_us(10u);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
  i2c_delay_us(10u);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
  i2c_delay_us(10u);

  /* 5. 重新交给外设（MspInit 会把引脚切回 AF_OD） */
  MX_I2C1_Init();

/*
 * 6. 探测一下：能收到 ACK 说明屏幕回来了。超时给 5ms。
 *    注意：这里不要再调 HAL_I2C_Unlock()。HAL 是被重复启动包了一层
 *    __HAL_LOCK 保护的，而 HAL_I2C_Master_Transmit 在超时返回时自己已经
 *    UNLOCK 过了；中途手动 Unlock 会破坏后续调用的加锁/解锁配对。
 */
  ok = (HAL_I2C_IsDeviceReady(&hi2c1, SSD1306_ADDR, 2u, 5u) == HAL_OK);
  return ok;
}

/* USER CODE END 1 */

