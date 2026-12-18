/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file    gpio.c
 * @brief   步进 DIR/EN 输出 + 编码器 Z 相 EXTI (BMI088 CS 保留)
 ******************************************************************************
 */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "gpio.h"

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/*----------------------------------------------------------------------------*/
/* Configure GPIO                                                             */
/*----------------------------------------------------------------------------*/
/* USER CODE BEGIN 1 */

/* USER CODE END 1 */

void MX_GPIO_Init(void)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable (F407VET6 LQFP100: only ports A-E + PH0/PH1) */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();

  /* ---- BMI088 CS (仍编译, 保持高电平) ---- */
  HAL_GPIO_WritePin(CS1_ACCEL_GPIO_Port, CS1_ACCEL_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(CS1_GYRO_GPIO_Port, CS1_GYRO_Pin, GPIO_PIN_SET);
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Pin = CS1_ACCEL_Pin;
  HAL_GPIO_Init(CS1_ACCEL_GPIO_Port, &GPIO_InitStruct);
  GPIO_InitStruct.Pin = CS1_GYRO_Pin;
  HAL_GPIO_Init(CS1_GYRO_GPIO_Port, &GPIO_InitStruct);

  /* ---- 步进 DIR0..3 输出, 初始低 (PB1/PA5/PB12/PB13; 天空星未引出 PB2) ---- */
  HAL_GPIO_WritePin(GPIOB, DIR0_Pin | DIR2_Pin | DIR3_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(DIR1_GPIO_Port, DIR1_Pin, GPIO_PIN_RESET);
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Pin = DIR0_Pin | DIR2_Pin | DIR3_Pin;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
  GPIO_InitStruct.Pin = DIR1_Pin;
  HAL_GPIO_Init(DIR1_GPIO_Port, &GPIO_InitStruct);

  /* ---- 步进 EN0..3 (PE0..PE3) 输出, 初始低(D36A 高电平才使能, 默认不锁轴) ---- */
  HAL_GPIO_WritePin(GPIOE, EN0_Pin | EN1_Pin | EN2_Pin | EN3_Pin, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = EN0_Pin | EN1_Pin | EN2_Pin | EN3_Pin;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /* ---- 停机位开关 8 路输入 (PE4/5/7/8/10/12/13/14, 上拉, 开关接地=低有效) ---- */
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Pin = SW0_Pin | SW1_Pin | SW2_Pin | SW3_Pin |
                        SW4_Pin | SW5_Pin | SW6_Pin | SW7_Pin;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /* ---- 编码器 Z 相 EXTI (下降沿, 上拉): PB14,PB15 / PD9,PD11 ---- */
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Pin = Z0_Pin | Z1_Pin;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
  GPIO_InitStruct.Pin = Z2_Pin | Z3_Pin;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /* ---- EXTI 中断: Z2=PD9 -> EXTI9_5; Z0/Z1/Z3 -> EXTI15_10 ---- */
  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
}

/* USER CODE BEGIN 2 */

/* USER CODE END 2 */
