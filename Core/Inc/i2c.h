/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    i2c.h
  * @brief   This file contains all the function prototypes for
  *          the i2c.c file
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
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __I2C_H__
#define __I2C_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include <stdbool.h>

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

extern I2C_HandleTypeDef hi2c1;

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

void MX_I2C1_Init(void);

/* USER CODE BEGIN Prototypes */

/*
 * I2C1 总线自恢复。
 *
 * 从机在传输中间被复位 / 电源跌落 / 受到干扰时，可能停在"正在移出 0"的状态，
 * 一直把 SDA 拉低不放，这时主机会看到 BUSY 置位且永远等不到空闲，
 * HAL_I2C_Master_Transmit() 每次都要耗满内部 25ms 超时。
 *
 * 恢复流程（标准 I2C 总线清障）：
 *   1. 反初始化外设，把 PB6/PB7 切成开漏 GPIO 输出，
 *      人为打 9 个 SCL 脉冲，把从机里剩余的位全部时钟出去直到它释放 SDA；
 *   2. 补一个手动的 STOP 条件；
 *   3. 重新 MX_I2C1_Init()。
 *
 * 返回 true 表示总线上确实有设备应答了（0x3C 有 ACK），可以继续刷屏。
 */
bool I2C1_BusRecover(void);

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __I2C_H__ */

