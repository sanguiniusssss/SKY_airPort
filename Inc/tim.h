/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    tim.h
  * @brief   TIM 句柄与初始化声明: 编码器 TIM1-4(QEI), 步进 STEP TIM8-11(PWM)
  ******************************************************************************
  */
/* USER CODE END Header */
#ifndef __TIM_H__
#define __TIM_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

extern TIM_HandleTypeDef htim1;   /* 编码器1 */
extern TIM_HandleTypeDef htim2;   /* 编码器2 */
extern TIM_HandleTypeDef htim3;   /* 编码器3 */
extern TIM_HandleTypeDef htim4;   /* 编码器4 */
extern TIM_HandleTypeDef htim8;   /* 步进 STEP1 */
extern TIM_HandleTypeDef htim9;   /* 步进 STEP2 */
extern TIM_HandleTypeDef htim10;  /* 步进 STEP3 */
extern TIM_HandleTypeDef htim11;  /* 步进 STEP4 */

void MX_TIM1_Init(void);
void MX_TIM2_Init(void);
void MX_TIM3_Init(void);
void MX_TIM4_Init(void);
void MX_TIM8_Init(void);
void MX_TIM9_Init(void);
void MX_TIM10_Init(void);
void MX_TIM11_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* __TIM_H__ */
