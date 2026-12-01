/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2023 STMicroelectronics.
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
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
/* BMI088(仍编译) CS 保持 */
#define CS1_ACCEL_Pin GPIO_PIN_4
#define CS1_ACCEL_GPIO_Port GPIOA
#define CS1_GYRO_Pin GPIO_PIN_0
#define CS1_GYRO_GPIO_Port GPIOB

/* 步进 DIR 输出 */
#define DIR0_Pin GPIO_PIN_1
#define DIR0_GPIO_Port GPIOB
#define DIR1_Pin GPIO_PIN_2
#define DIR1_GPIO_Port GPIOB
#define DIR2_Pin GPIO_PIN_12
#define DIR2_GPIO_Port GPIOB
#define DIR3_Pin GPIO_PIN_13
#define DIR3_GPIO_Port GPIOB
/* 步进 EN 输出 (D36A 高电平使能) */
#define EN0_Pin GPIO_PIN_0
#define EN0_GPIO_Port GPIOE
#define EN1_Pin GPIO_PIN_1
#define EN1_GPIO_Port GPIOE
#define EN2_Pin GPIO_PIN_2
#define EN2_GPIO_Port GPIOE
#define EN3_Pin GPIO_PIN_3
#define EN3_GPIO_Port GPIOE
/* 编码器 Z 相 EXTI */
#define Z0_Pin GPIO_PIN_14
#define Z0_GPIO_Port GPIOB
#define Z1_Pin GPIO_PIN_15
#define Z1_GPIO_Port GPIOB
#define Z2_Pin GPIO_PIN_9
#define Z2_GPIO_Port GPIOD
#define Z3_Pin GPIO_PIN_11
#define Z3_GPIO_Port GPIOD
#define Z0_EXTI_IRQn EXTI15_10_IRQn
#define Z1_EXTI_IRQn EXTI15_10_IRQn
#define Z2_EXTI_IRQn EXTI9_5_IRQn
#define Z3_EXTI_IRQn EXTI15_10_IRQn
/* 停机位开关 8 路输入(降落/到位, 每 pad 2 路; 上拉, 开关接地=低有效) */
#define SW0_Pin GPIO_PIN_4
#define SW0_GPIO_Port GPIOE
#define SW1_Pin GPIO_PIN_5
#define SW1_GPIO_Port GPIOE
#define SW2_Pin GPIO_PIN_7
#define SW2_GPIO_Port GPIOE
#define SW3_Pin GPIO_PIN_8
#define SW3_GPIO_Port GPIOE
#define SW4_Pin GPIO_PIN_10
#define SW4_GPIO_Port GPIOE
#define SW5_Pin GPIO_PIN_12
#define SW5_GPIO_Port GPIOE
#define SW6_Pin GPIO_PIN_13
#define SW6_GPIO_Port GPIOE
#define SW7_Pin GPIO_PIN_14
#define SW7_GPIO_Port GPIOE

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
