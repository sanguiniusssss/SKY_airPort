/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    tim.c
  * @brief   TIM 配置: 4 路编码器(QEI) + 4 路步进 STEP(PWM)
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "tim.h"

/* USER CODE BEGIN 0 */
/* 编码器 QEI: TIM1(PE9/PE11) TIM2(PA15/PA1) TIM3(PB4/PB5) TIM4(PD12/PD13)
 *   (TIM2_CH2 的 PB3 在天空星未引出, 改用另一复用脚 PA1, 见规格书引脚定义)
 * 步进 STEP : TIM8_CH3(PC8) TIM9_CH2(PE6) TIM10_CH1(PB8) TIM11_CH1(PB9)
 *   注意: PA5 是 TIM8_CH1N(互补通道), 不能当主通道 CH1 用; PE6 是 TIM9_CH2 不是 CH1.
 *         TIM8_CH1/CH2 在 PC6/PC7, 与 USART6 冲突, 故改用 CH3.
 */
/* USER CODE END 0 */

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim8;
TIM_HandleTypeDef htim9;
TIM_HandleTypeDef htim10;
TIM_HandleTypeDef htim11;

/* 通用: 配置一路编码器(QEI, TI12 四倍频) */
static void TIM_EncoderConfig(TIM_HandleTypeDef *h, TIM_TypeDef *inst)
{
  TIM_Encoder_InitTypeDef sCfg = {0};
  TIM_MasterConfigTypeDef sM = {0};

  h->Instance = inst;
  h->Init.Prescaler = 0;
  h->Init.CounterMode = TIM_COUNTERMODE_UP;
  h->Init.Period = 0xFFFF;
  h->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  h->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sCfg.EncoderMode = TIM_ENCODERMODE_TI12;
  sCfg.IC1Polarity = TIM_ICPOLARITY_RISING;
  sCfg.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sCfg.IC1Prescaler = TIM_ICPSC_DIV1;
  sCfg.IC1Filter = 6;
  sCfg.IC2Polarity = TIM_ICPOLARITY_RISING;
  sCfg.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sCfg.IC2Prescaler = TIM_ICPSC_DIV1;
  sCfg.IC2Filter = 6;
  if (HAL_TIM_Encoder_Init(h, &sCfg) != HAL_OK)
  {
    Error_Handler();
  }
  sM.MasterOutputTrigger = TIM_TRGO_RESET;
  sM.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(h, &sM) != HAL_OK)
  {
    Error_Handler();
  }
}

/* 通用: 配置一路步进 STEP PWM (指定通道, 初始低速; 运行期由 StepMotor 模块改 PSC/ARR/CCR) */
static void TIM_StepPwmConfig(TIM_HandleTypeDef *h, TIM_TypeDef *inst, uint32_t channel)
{
  TIM_ClockConfigTypeDef sClk = {0};
  TIM_MasterConfigTypeDef sM = {0};
  TIM_OC_InitTypeDef sO = {0};

  h->Instance = inst;
  h->Init.Prescaler = 167;         /* ~1MHz @168M, 运行期会重设 */
  h->Init.CounterMode = TIM_COUNTERMODE_UP;
  h->Init.Period = 65535;
  h->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  h->Init.RepetitionCounter = 0;
  h->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(h) != HAL_OK)
  {
    Error_Handler();
  }
  sClk.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(h, &sClk) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(h) != HAL_OK)
  {
    Error_Handler();
  }
  sM.MasterOutputTrigger = TIM_TRGO_RESET;
  sM.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  /* TIM9/10/11 不是主模式定时器, 不调用主同步配置 */
  if (inst == TIM8)
  {
    if (HAL_TIMEx_MasterConfigSynchronization(h, &sM) != HAL_OK)
    {
      Error_Handler();
    }
  }
  sO.OCMode = TIM_OCMODE_PWM1;
  sO.Pulse = 0;
  sO.OCPolarity = TIM_OCPOLARITY_HIGH;
  sO.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(h, &sO, channel) != HAL_OK)
  {
    Error_Handler();
  }
}

void MX_TIM1_Init(void)  { TIM_EncoderConfig(&htim1, TIM1); }
void MX_TIM2_Init(void)  { TIM_EncoderConfig(&htim2, TIM2); }
void MX_TIM3_Init(void)  { TIM_EncoderConfig(&htim3, TIM3); }
void MX_TIM4_Init(void)  { TIM_EncoderConfig(&htim4, TIM4); }
void MX_TIM8_Init(void)  { TIM_StepPwmConfig(&htim8, TIM8, TIM_CHANNEL_3); }  /* PC8  = STEP0 */
void MX_TIM9_Init(void)  { TIM_StepPwmConfig(&htim9, TIM9, TIM_CHANNEL_2); }  /* PE6  = STEP1 */
void MX_TIM10_Init(void) { TIM_StepPwmConfig(&htim10, TIM10, TIM_CHANNEL_1); } /* PB8  = STEP2 */
void MX_TIM11_Init(void) { TIM_StepPwmConfig(&htim11, TIM11, TIM_CHANNEL_1); } /* PB9  = STEP3 */

/* MSP: 时钟使能 + GPIO 复用(编码器输入 / STEP 输出) */
void HAL_TIM_Base_MspInit(TIM_HandleTypeDef *tim_baseHandle)
{
  GPIO_InitTypeDef g = {0};
  g.Mode = GPIO_MODE_AF_PP;
  g.Pull = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_HIGH;

  if (tim_baseHandle->Instance == TIM1)
  {
    __HAL_RCC_TIM1_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    /* PE9=CH1, PE11=CH2 */
    g.Pin = GPIO_PIN_9 | GPIO_PIN_11;
    g.Alternate = GPIO_AF1_TIM1;
    HAL_GPIO_Init(GPIOE, &g);
  }
  else if (tim_baseHandle->Instance == TIM2)
  {
    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    /* PA15=CH1, PA1=CH2 (PB3 天空星未引出) */
    g.Pin = GPIO_PIN_15 | GPIO_PIN_1;
    g.Alternate = GPIO_AF1_TIM2;
    HAL_GPIO_Init(GPIOA, &g);
  }
  else if (tim_baseHandle->Instance == TIM3)
  {
    __HAL_RCC_TIM3_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    /* PB4=CH1, PB5=CH2 */
    g.Pin = GPIO_PIN_4 | GPIO_PIN_5;
    g.Alternate = GPIO_AF2_TIM3;
    HAL_GPIO_Init(GPIOB, &g);
  }
  else if (tim_baseHandle->Instance == TIM4)
  {
    __HAL_RCC_TIM4_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    /* PD12=CH1, PD13=CH2 */
    g.Pin = GPIO_PIN_12 | GPIO_PIN_13;
    g.Alternate = GPIO_AF2_TIM4;
    HAL_GPIO_Init(GPIOD, &g);
  }
  else if (tim_baseHandle->Instance == TIM8)
  {
    __HAL_RCC_TIM8_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    g.Pin = GPIO_PIN_8;          /* PC8 = TIM8_CH3 = STEP0 (PA5 只是 CH1N, 不能做主输出) */
    g.Alternate = GPIO_AF3_TIM8;
    HAL_GPIO_Init(GPIOC, &g);
  }
  else if (tim_baseHandle->Instance == TIM9)
  {
    __HAL_RCC_TIM9_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    g.Pin = GPIO_PIN_6;          /* PE6 = TIM9_CH2 = STEP1 */
    g.Alternate = GPIO_AF3_TIM9;
    HAL_GPIO_Init(GPIOE, &g);
  }
  else if (tim_baseHandle->Instance == TIM10)
  {
    __HAL_RCC_TIM10_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    g.Pin = GPIO_PIN_8;          /* PB8 = STEP3 */
    g.Alternate = GPIO_AF3_TIM10;
    HAL_GPIO_Init(GPIOB, &g);
  }
  else if (tim_baseHandle->Instance == TIM11)
  {
    __HAL_RCC_TIM11_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    g.Pin = GPIO_PIN_9;          /* PB9 = STEP4 */
    g.Alternate = GPIO_AF3_TIM11;
    HAL_GPIO_Init(GPIOB, &g);
  }
}

/* HAL_TIM_Encoder_Init 只回调 Encoder_MspInit(默认弱空), 这里复用到 Base 的时钟+GPIO 配置,
   否则 TIM1~4 的时钟/复用脚不会开启, 编码器计数恒为 0. */
void HAL_TIM_Encoder_MspInit(TIM_HandleTypeDef *htim)
{
  HAL_TIM_Base_MspInit(htim);
}

void HAL_TIM_Base_MspDeInit(TIM_HandleTypeDef *tim_baseHandle)
{
  if (tim_baseHandle->Instance == TIM1)      { __HAL_RCC_TIM1_CLK_DISABLE(); }
  else if (tim_baseHandle->Instance == TIM2) { __HAL_RCC_TIM2_CLK_DISABLE(); }
  else if (tim_baseHandle->Instance == TIM3) { __HAL_RCC_TIM3_CLK_DISABLE(); }
  else if (tim_baseHandle->Instance == TIM4) { __HAL_RCC_TIM4_CLK_DISABLE(); }
  else if (tim_baseHandle->Instance == TIM8) { __HAL_RCC_TIM8_CLK_DISABLE(); }
  else if (tim_baseHandle->Instance == TIM9) { __HAL_RCC_TIM9_CLK_DISABLE(); }
  else if (tim_baseHandle->Instance == TIM10){ __HAL_RCC_TIM10_CLK_DISABLE(); }
  else if (tim_baseHandle->Instance == TIM11){ __HAL_RCC_TIM11_CLK_DISABLE(); }
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
