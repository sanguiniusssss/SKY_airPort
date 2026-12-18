/**
 * @file pad_switch.c
 * @brief 停机位开关输入模块实现(轮询 + 计数去抖, 经 bsp_gpio)
 */
#include "pad_switch.h"
#include <stdlib.h>
#include <string.h>

#define PAD_SWITCH_DEFAULT_DEBOUNCE 3

static PadSwitchInstance *pad_switch_instance[PAD_SWITCH_CNT] = {0};
static uint8_t pad_switch_idx;

PadSwitchInstance *PadSwitchRegister(PadSwitch_Init_Config_s *init_config)
{
    if (init_config == NULL || pad_switch_idx >= PAD_SWITCH_CNT)
        while (1)
            ; /* 非法配置或超过实例上限 */

    PadSwitchInstance *_instance = (PadSwitchInstance *)malloc(sizeof(PadSwitchInstance));
    if (!_instance) Error_Handler();
    memset(_instance, 0, sizeof(PadSwitchInstance));

    GPIO_Init_Config_s gpio_config = {
        .GPIOx = init_config->GPIOx,
        .GPIO_Pin = init_config->GPIO_Pin,
        .exti_mode = GPIO_EXTI_MODE_NONE,
        .gpio_model_callback = NULL,
        .id = _instance};
    _instance->gpio = GPIORegister(&gpio_config);

    _instance->active_level    = init_config->active_level;
    _instance->debounce_target = (init_config->debounce_count > 0) ? init_config->debounce_count : PAD_SWITCH_DEFAULT_DEBOUNCE;
    _instance->stable_active   = 0;
    _instance->counter         = 0;

    pad_switch_instance[pad_switch_idx++] = _instance;
    return _instance;
}

void PadSwitchScan(void)
{
    for (uint8_t i = 0; i < pad_switch_idx; i++)
    {
        PadSwitchInstance *_instance = pad_switch_instance[i];

        /* 原始电平: 1=高, 0=低; 是否有效取决于 active_level */
        uint8_t raw_level    = (GPIORead(_instance->gpio) == GPIO_PIN_SET) ? 1U : 0U;
        uint8_t raw_active   = (raw_level == _instance->active_level) ? 1U : 0U;

        if (raw_active == _instance->stable_active)
        {
            _instance->counter = 0; /* 已稳定, 清计数 */
        }
        else
        {
            _instance->counter++;
            if (_instance->counter >= _instance->debounce_target)
            {
                _instance->stable_active = raw_active;
                _instance->counter = 0;
            }
        }
    }
}

uint8_t PadSwitchIsActive(PadSwitchInstance *_instance)
{
    return _instance ? _instance->stable_active : 0;
}
