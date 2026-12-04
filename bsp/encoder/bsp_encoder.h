/**
 * @file bsp_encoder.h
 * @brief 编码器底层(BSP): GMR 增量编码器(A/B 正交 + 可选 Z).
 *
 * 分层: HAL 仅出现在本 BSP 文件; 上层 module/app 通过本接口读取.
 *   - A/B: TIM 编码器模式(QEI)计数, 16 位差分累加成多圈 int32(处理 CNT 回绕).
 *   - Z  : 可选, 经 bsp_gpio 注册 EXTI, 记圈数(带方向)与该时刻计数.
 *
 * 前提: QEI 定时器需已在 CubeMX 配为 Encoder Mode; 接 Z 时需在板级配好该脚 EXTI/NVIC 并让
 *       it.c 对该 EXTI 线调用 HAL_GPIO_EXTI_IRQHandler(pin)(bsp_gpio 统一分发).
 */
#ifndef BSP_ENCODER_H
#define BSP_ENCODER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "bsp_gpio.h"
#include <stdint.h>

#define ENCODER_CNT 8

typedef struct
{
    TIM_HandleTypeDef *htim;      // QEI 定时器(已配 Encoder Mode)
    uint16_t counts_per_rev;      // AB 四倍频每圈计数(如 4096; 传 0 视为 4096)
    int8_t   sign;                // 计数方向修正(+1/-1), 传 0 视为 +1
    GPIO_TypeDef *z_port;         // Z 相端口(可选); z_pin==0 表示不接
    uint16_t      z_pin;
    GPIO_EXTI_MODE_e z_exti_mode; // Z 相边沿(通常 GPIO_EXTI_MODE_FALLING)
} Encoder_Init_Config_s;

typedef struct
{
    Encoder_Init_Config_s cfg;
    volatile uint16_t last_hw;    // 上次硬件计数(差分用)
    volatile int32_t  count;      // 多圈累计计数
    volatile int32_t  z_count;    // Z 圈数(带方向)
    volatile int32_t  count_at_z; // 最近一次 Z 时的累计计数
    volatile int32_t  speed_prev; // 速度计算用上次计数
} EncoderInstance;

/** @brief 注册一路编码器, 启动 QEI 计数 */
EncoderInstance *EncoderRegister(Encoder_Init_Config_s *init_config);

/** @brief 读取多圈累计计数(内部完成 16 位差分累加) */
int32_t EncoderGetCount(EncoderInstance *_instance);

/** @brief 累计角度(度) */
float EncoderGetAngle(EncoderInstance *_instance);

/** @brief 清零累计计数与 Z 记录 */
void EncoderSetZero(EncoderInstance *_instance);

/** @brief Z 相圈数 / 最近 Z 时计数 */
int32_t EncoderGetZCount(EncoderInstance *_instance);
int32_t EncoderGetCountAtLastZ(EncoderInstance *_instance);

/** @brief 角速度(度/秒), dt_s 为两次调用间隔 */
float EncoderGetSpeedDps(EncoderInstance *_instance, float dt_s);

#ifdef __cplusplus
}
#endif

#endif /* BSP_ENCODER_H */
