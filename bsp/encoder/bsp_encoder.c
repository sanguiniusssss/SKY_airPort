/**
 * @file bsp_encoder.c
 * @brief 编码器底层(BSP)实现: 仅在此处出现 HAL.
 */
#include "bsp_encoder.h"

void EncoderBSPStart(TIM_HandleTypeDef *htim)
{
    HAL_TIM_Encoder_Start(htim, TIM_CHANNEL_ALL);
}

uint16_t EncoderBSPReadCounter(TIM_HandleTypeDef *htim)
{
    return (uint16_t)__HAL_TIM_GET_COUNTER(htim);
}

int8_t EncoderBSPDirection(TIM_HandleTypeDef *htim)
{
    /* 编码器模式下 CNT 方向由硬件写 CR1.DIR: 0 上计数 / 1 下计数 */
    return ((htim->Instance->CR1 & TIM_CR1_DIR) != 0U) ? -1 : 1;
}
