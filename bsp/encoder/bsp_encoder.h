/**
 * @file bsp_encoder.h
 * @brief 编码器底层(BSP): 封装 TIM 编码器模式的 HAL 调用, 供 module 层使用.
 */
#ifndef BSP_ENCODER_H
#define BSP_ENCODER_H

#include "tim.h"
#include <stdint.h>

/** @brief 启动 QEI 计数(timer 需已在 CubeMX 配为 Encoder Mode) */
void EncoderBSPStart(TIM_HandleTypeDef *htim);

/** @brief 读取硬件计数(16 位) */
uint16_t EncoderBSPReadCounter(TIM_HandleTypeDef *htim);

/** @brief 编码器计数方向: +1 上计数 / -1 下计数(读 TIMx_CR1.DIR) */
int8_t EncoderBSPDirection(TIM_HandleTypeDef *htim);

#endif /* BSP_ENCODER_H */
