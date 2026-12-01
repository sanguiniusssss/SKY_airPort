/**
 * @file encoder.c
 * @brief 增量式编码器模块实现 (A/B QEI 差分累加 + 可选 Z 相 EXTI)
 * @note  HAL 已下沉到 bsp_encoder / bsp_gpio, 本模块只调 BSP.
 */
#include "encoder.h"
#include "bsp_encoder.h"
#include <stdlib.h>
#include <string.h>

static EncoderInstance *encoder_instance[ENCODER_CNT] = {0};
static uint8_t encoder_idx;

/* 读一次硬件计数并做 16 位差分累加(处理 CNT 回绕), 返回本次增量 */
static int32_t read_raw_delta(EncoderInstance *_instance)
{
    uint16_t hw_count = EncoderBSPReadCounter(_instance->cfg.htim);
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
    int8_t direction_sign = EncoderBSPDirection(_instance->cfg.htim); /* +1/-1 */
    if (_instance->cfg.sign < 0)
    {
        direction_sign = -direction_sign;
    } 
    _instance->z_count += direction_sign;
    (void)EncoderGetCount(_instance);
    _instance->count_at_z = _instance->count;
}

EncoderInstance *EncoderRegister(Encoder_Init_Config_s *init_config)
{
    if (init_config == NULL || encoder_idx >= ENCODER_CNT)
        {
            while (1); /* 非法配置或超过实例上限 */
        }

    EncoderInstance *_instance = (EncoderInstance *)malloc(sizeof(EncoderInstance));
    memset(_instance, 0, sizeof(EncoderInstance));
    _instance->cfg = *init_config;
    if (_instance->cfg.counts_per_rev == 0) _instance->cfg.counts_per_rev = 4096;
    if (_instance->cfg.sign == 0) _instance->cfg.sign = 1;

    /* 启动 QEI 计数(timer 需已在 CubeMX 配为 Encoder Mode) */
    EncoderBSPStart(_instance->cfg.htim);
    _instance->last_hw    = EncoderBSPReadCounter(_instance->cfg.htim);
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
    uint32_t primask = __get_PRIMASK();//读取当前中断屏蔽状态
    __disable_irq();//关全局中断
    (void)read_raw_delta(_instance);
    int32_t count = _instance->count;
    if (primask == 0U) __enable_irq();
    return count;//返回多圈累计计数（有符号）
}

float EncoderGetAngle(EncoderInstance *_instance)
{
    if (_instance == NULL || _instance->cfg.counts_per_rev == 0) return 0.0f;
    return (float)EncoderGetCount(_instance) * 360.0f / (float)_instance->cfg.counts_per_rev;//当前实时、多圈累计的机械转角
}

void EncoderSetZero(EncoderInstance *_instance)
{
    if (_instance == NULL) return;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    (void)read_raw_delta(_instance); /* 吸收当前硬件计数 */
    _instance->count = 0;
    _instance->z_count = 0;
    _instance->count_at_z = 0;
    _instance->speed_prev = 0;
    if (primask == 0U) __enable_irq();
}

int32_t EncoderGetZCount(EncoderInstance *_instance)      { return _instance ? _instance->z_count : 0; }//返回累计的有向 Z 圈数
int32_t EncoderGetCountAtLastZ(EncoderInstance *_instance){ return _instance ? _instance->count_at_z : 0; }//返回最近一次 Z 信号到来时刻的累计计数

float EncoderGetSpeedDps(EncoderInstance *_instance, float dt_s)
{
    if (_instance == NULL || dt_s <= 0.0f || _instance->cfg.counts_per_rev == 0) return 0.0f;
    int32_t now_count = EncoderGetCount(_instance);
    int32_t delta_count = now_count - _instance->speed_prev;
    _instance->speed_prev = now_count;
    return (float)delta_count * 360.0f / (float)_instance->cfg.counts_per_rev / dt_s;
}//该编码器轴当前的平均转动角速度
