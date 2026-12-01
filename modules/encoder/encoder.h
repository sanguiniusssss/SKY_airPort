/**
 * @file encoder.h
 * @brief 增量式编码器模块 (MT6816/GMR: A/B 正交 + 可选 Z 相)
 *
 * A/B 相: 用 TIM 编码器模式(QEI)计数, 本模块按 16 位差分累加成多圈 int32,
 *         不依赖溢出中断(参考 WHEELTEC bsp_encoder / MSPM0 encoder).
 * Z 相  : 可选. 用 bsp_gpio 注册 EXTI, 每次 Z 命中记录圈数(带方向)与该时刻计数.
 *
 * 使用前提:
 *   - QEI 定时器需在 CubeMX 中配为 Encoder Mode (MX_TIMx_Init 已完成 HAL_TIM_Encoder 配置).
 *   - 若接 Z 相, 需在板级把该引脚配置为 EXTI(边沿), 并保证 it.c 对对应 EXTI 线调用了
 *     HAL_GPIO_EXTI_IRQHandler(该pin)(框架 bsp_gpio 统一分发). 本模块只做计数, 不做引脚/NVIC 配置.
 *
 * 位置闭环/速度环由上层(步进闭环模块)实现, 本模块只提供原始反馈.
 */
#ifndef ENCODER_H
#define ENCODER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "bsp_gpio.h"   /* 复用 bsp_gpio 的 EXTI 分发处理 Z 相 */

#define ENCODER_CNT 8

typedef struct
{
    TIM_HandleTypeDef *htim;       // QEI 定时器句柄(已配 Encoder Mode)
    uint16_t counts_per_rev;       // AB 四倍频每圈计数(如 4096; 传 0 视为 4096)
    int8_t   sign;                 // 计数方向修正(+1/-1), 传 0 视为 +1

    GPIO_TypeDef *z_port;          // Z 相端口(可选); z_pin==0 表示不接 Z
    uint16_t      z_pin;
    GPIO_EXTI_MODE_e z_exti_mode;  // Z 相边沿(通常 GPIO_EXTI_MODE_FALLING)
} Encoder_Init_Config_s;

typedef struct
{
    Encoder_Init_Config_s cfg;
    volatile uint16_t last_hw;     // 上次硬件计数(用于差分)
    volatile int32_t  count;       // 多圈累计计数
    volatile int32_t  z_count;     // Z 圈数(带方向)
    volatile int32_t  count_at_z;  // 最近一次 Z 时的累计计数
    volatile int32_t  speed_prev;  // 速度计算用上次计数
} EncoderInstance;

/** @brief 注册一路编码器, 启动 QEI 计数 */
EncoderInstance *EncoderRegister(Encoder_Init_Config_s *init_config);

/** @brief 读取多圈累计计数(内部完成 16 位差分累加, 可随时调用) */
int32_t EncoderGetCount(EncoderInstance *_instance);

/** @brief 累计角度(度), 基于 counts_per_rev */
float EncoderGetAngle(EncoderInstance *_instance);

/** @brief 清零累计计数与 Z 记录 */
void EncoderSetZero(EncoderInstance *_instance);

/** @brief Z 相圈数 / 最近 Z 时计数 */
int32_t EncoderGetZCount(EncoderInstance *_instance);
int32_t EncoderGetCountAtLastZ(EncoderInstance *_instance);

/** @brief 角速度(度/秒), dt_s 为两次调用间隔(秒) */
float EncoderGetSpeedDps(EncoderInstance *_instance, float dt_s);

#ifdef __cplusplus
}
#endif

#endif /* ENCODER_H */
