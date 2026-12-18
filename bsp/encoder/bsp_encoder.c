/**
 * @file bsp_encoder.c
 * @brief 编码器底层(BSP)实现: HAL 仅出现在此处; Z 相经 bsp_gpio.
 */
#include "bsp_encoder.h"
#include <stdlib.h>
#include <string.h>

static EncoderInstance *encoder_instance[ENCODER_CNT] = {0};
static uint8_t encoder_idx;

/* 读一次硬件计数并做 16 位差分累加(处理 CNT 回绕), 返回本次增量 */
static int32_t read_raw_delta(EncoderInstance *_instance)
{
    uint16_t hw_count = (uint16_t)__HAL_TIM_GET_COUNTER(_instance->cfg.htim);
    int16_t delta     = (int16_t)(hw_count - _instance->last_hw);
    _instance->last_hw = hw_count;
    int32_t signed_delta = (int32_t)_instance->cfg.sign * (int32_t)delta;
    _instance->count += signed_delta;
    return signed_delta;
}

/* Z 相 bsp_gpio 回调: gpio->id 指向 EncoderInstance */
static void encoder_z_callback(GPIOInstance *_gpio)
{
    EncoderInstance *_instance = (EncoderInstance *)_gpio->id;
    if (_instance == NULL) return;
    /* 编码器模式下 CNT 方向由硬件写 CR1.DIR: 0 上计数 / 1 下计数 */
    int8_t direction_sign = ((_instance->cfg.htim->Instance->CR1 & TIM_CR1_DIR) != 0U) ? -1 : 1;
    if (_instance->cfg.sign < 0) direction_sign = -direction_sign;
    _instance->z_count += direction_sign;
    (void)EncoderGetCount(_instance);
    _instance->count_at_z = _instance->count;
}

EncoderInstance *EncoderRegister(Encoder_Init_Config_s *init_config)
{
    if (init_config == NULL || encoder_idx >= ENCODER_CNT)
        while (1)
            ; /* 非法配置或超过实例上限 */

    EncoderInstance *_instance = (EncoderInstance *)malloc(sizeof(EncoderInstance));
    if (_instance == NULL)
        while (1)
            ; /* 内存不足 */
    memset(_instance, 0, sizeof(EncoderInstance));
    _instance->cfg = *init_config;
    if (_instance->cfg.counts_per_rev == 0) _instance->cfg.counts_per_rev = 4096;
    if (_instance->cfg.sign == 0) _instance->cfg.sign = 1;

    /* 启动 QEI 计数(timer 需已在 CubeMX 配为 Encoder Mode) */
    if (HAL_TIM_Encoder_Start(_instance->cfg.htim, TIM_CHANNEL_ALL) != HAL_OK) Error_Handler();
    _instance->last_hw    = (uint16_t)__HAL_TIM_GET_COUNTER(_instance->cfg.htim);
    _instance->count      = 0;
    _instance->z_count    = 0;
    _instance->count_at_z = 0;
    _instance->speed_prev = 0;

    /* 可选: 注册 Z 相 GPIO 实例(边沿中断计数) */
    if (_instance->cfg.z_pin != 0 && _instance->cfg.z_port != NULL)
    {
        GPIO_Init_Config_s z_gpio_config = {0};
        z_gpio_config.GPIOx = _instance->cfg.z_port;
        z_gpio_config.GPIO_Pin = _instance->cfg.z_pin;
        z_gpio_config.exti_mode = _instance->cfg.z_exti_mode;
        z_gpio_config.gpio_model_callback = encoder_z_callback;
        z_gpio_config.id = _instance;
        GPIORegister(&z_gpio_config);
    }

    encoder_instance[encoder_idx++] = _instance;
    return _instance;
}

int32_t EncoderGetCount(EncoderInstance *_instance)
{
    if (_instance == NULL) return 0;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    (void)read_raw_delta(_instance);
    int32_t count = _instance->count;
    if (primask == 0U) __enable_irq();
    return count;
}

float EncoderGetAngle(EncoderInstance *_instance)
{
    if (_instance == NULL || _instance->cfg.counts_per_rev == 0) return 0.0f;
    return (float)EncoderGetCount(_instance) * 360.0f / (float)_instance->cfg.counts_per_rev;
}

void EncoderSetZero(EncoderInstance *_instance)
{
    if (_instance == NULL) return;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    (void)read_raw_delta(_instance);
    _instance->count = 0;
    _instance->z_count = 0;
    _instance->count_at_z = 0;
    _instance->speed_prev = 0;
    if (primask == 0U) __enable_irq();
}

int32_t EncoderGetZCount(EncoderInstance *_instance)      { return _instance ? _instance->z_count : 0; }
int32_t EncoderGetCountAtLastZ(EncoderInstance *_instance){ return _instance ? _instance->count_at_z : 0; }

float EncoderGetSpeedDps(EncoderInstance *_instance, float dt_s)
{
    if (_instance == NULL || dt_s <= 0.0f || _instance->cfg.counts_per_rev == 0) return 0.0f;
    int32_t now_count = EncoderGetCount(_instance);
    int32_t delta_count = now_count - _instance->speed_prev;
    _instance->speed_prev = now_count;
    return (float)delta_count * 360.0f / (float)_instance->cfg.counts_per_rev / dt_s;
}
