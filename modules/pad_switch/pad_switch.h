/**
 * @file pad_switch.h
 * @brief 停机位开关输入模块(降落/到位检测). 8 路数字量输入, 轮询 + 去抖.
 *
 * 分层: 通过 bsp_gpio 读输入(不直接 HAL). 引脚需在板级(gpio.c)配为输入(带上/下拉).
 */
#ifndef PAD_SWITCH_H
#define PAD_SWITCH_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stdint.h"
#include "bsp_gpio.h"

#define PAD_SWITCH_CNT 8

typedef struct
{
    GPIO_TypeDef *GPIOx;        // 端口
    uint16_t      GPIO_Pin;     // 引脚
    uint8_t       active_level; // 有效电平: 1=高电平有效, 0=低电平有效(开关接地)
    uint8_t       debounce_count; // 去抖所需连续稳定采样次数, 0 用默认(3)
} PadSwitch_Init_Config_s;

typedef struct
{
    GPIOInstance *gpio;
    uint8_t       active_level;
    uint8_t       debounce_target;
    uint8_t       stable_active; // 去抖后的有效状态(1=有效)
    uint8_t       counter;
} PadSwitchInstance;

/** @brief 注册一路开关输入 */
PadSwitchInstance *PadSwitchRegister(PadSwitch_Init_Config_s *init_config);

/** @brief 周期扫描全部开关并更新去抖状态(由控制任务周期调用) */
void PadSwitchScan(void);

/** @brief 读取去抖后的有效状态(1=开关有效) */
uint8_t PadSwitchIsActive(PadSwitchInstance *_instance);

#ifdef __cplusplus
}
#endif

#endif /* PAD_SWITCH_H */
