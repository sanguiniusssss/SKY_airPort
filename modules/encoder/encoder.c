/**
 * @file encoder.c
 * @brief 增量式编码器模块实现 (A/B QEI 差分累加 + 可选 Z 相 EXTI)
 * @note  参考 WHEELTEC bsp_encoder(F407) / encoder.c(MSPM0).
 */
#include "encoder.h"
#include <stdlib.h>
#include <string.h>

static EncoderInstance *s_enc[ENCODER_CNT] = {0};
static uint8_t s_idx;

/* 读一次硬件计数并做 16 位差分累加(处理 CNT 回绕), 返回本次增量 */
static int32_t enc_read_raw_delta(EncoderInstance *e)
{
    uint16_t now = (uint16_t)__HAL_TIM_GET_COUNTER(e->cfg.htim);
    int16_t  d   = (int16_t)(now - e->last_hw);
    e->last_hw   = now;
    int32_t sd = (int32_t)e->cfg.sign * (int32_t)d;
    e->count += sd;
    return sd;
}

/* Z 相 bsp_gpio 回调: gpio->id 指向 EncoderInstance */
static void encoder_z_callback(GPIOInstance *gpio)
{
    EncoderInstance *e = (EncoderInstance *)gpio->id;
    if (e == NULL) return;
    /* 编码器模式下 CNT 方向由硬件写 CR1.DIR: 0 上计数 / 1 下计数 */
    uint8_t down = ((e->cfg.htim->Instance->CR1 & TIM_CR1_DIR) != 0U) ? 1U : 0U;
    int8_t ds = down ? -1 : +1;
    if (e->cfg.sign < 0) ds = -ds;
    e->z_count += ds;
    (void)EncoderGetCount(e);
    e->count_at_z = e->count;
}

EncoderInstance *EncoderRegister(Encoder_Init_Config_s *cfg)
{
    if (cfg == NULL || s_idx >= ENCODER_CNT)
        while (1)
            ; /* 非法配置或超过实例上限 */

    EncoderInstance *e = (EncoderInstance *)malloc(sizeof(EncoderInstance));
    memset(e, 0, sizeof(EncoderInstance));
    e->cfg = *cfg;
    if (e->cfg.counts_per_rev == 0) e->cfg.counts_per_rev = 4096;
    if (e->cfg.sign == 0) e->cfg.sign = 1;

    /* 启动 QEI 计数(timer 需已在 CubeMX 配为 Encoder Mode) */
    HAL_TIM_Encoder_Start(e->cfg.htim, TIM_CHANNEL_ALL);
    e->last_hw   = (uint16_t)__HAL_TIM_GET_COUNTER(e->cfg.htim);
    e->count     = 0;
    e->z_count   = 0;
    e->count_at_z = 0;
    e->speed_prev = 0;

    /* 可选: 注册 Z 相 GPIO 实例(边沿中断计数) */
    if (e->cfg.z_pin != 0 && e->cfg.z_port != NULL)
    {
        GPIO_Init_Config_s gcfg = {0};
        gcfg.GPIOx = e->cfg.z_port;
        gcfg.GPIO_Pin = e->cfg.z_pin;
        gcfg.exti_mode = e->cfg.z_exti_mode;
        gcfg.gpio_model_callback = encoder_z_callback;
        gcfg.id = e;
        GPIORegister(&gcfg);
    }

    s_enc[s_idx++] = e;
    return e;
}

int32_t EncoderGetCount(EncoderInstance *e)
{
    if (e == NULL) return 0;
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    (void)enc_read_raw_delta(e);
    int32_t c = e->count;
    if (pm == 0U) __enable_irq();
    return c;
}

float EncoderGetAngle(EncoderInstance *e)
{
    if (e == NULL || e->cfg.counts_per_rev == 0) return 0.0f;
    return (float)EncoderGetCount(e) * 360.0f / (float)e->cfg.counts_per_rev;
}

void EncoderSetZero(EncoderInstance *e)
{
    if (e == NULL) return;
    uint32_t pm = __get_PRIMASK();
    __disable_irq();
    (void)enc_read_raw_delta(e); /* 吸收当前硬件计数, 使 last_hw 对齐 */
    e->count = 0;
    e->z_count = 0;
    e->count_at_z = 0;
    e->speed_prev = 0;
    if (pm == 0U) __enable_irq();
}

int32_t EncoderGetZCount(EncoderInstance *e)      { return e ? e->z_count : 0; }
int32_t EncoderGetCountAtLastZ(EncoderInstance *e){ return e ? e->count_at_z : 0; }

float EncoderGetSpeedDps(EncoderInstance *e, float dt_s)
{
    if (e == NULL || dt_s <= 0.0f || e->cfg.counts_per_rev == 0) return 0.0f;
    int32_t c = EncoderGetCount(e);
    int32_t d = c - e->speed_prev;
    e->speed_prev = c;
    return (float)d * 360.0f / (float)e->cfg.counts_per_rev / dt_s;
}
