/**
 * @file step_motor.c
 * @brief D36A 步进电机驱动实现 (STEP=定时器PWM, DIR/EN=GPIO)
 * @note  移植自 WHEELTEC MSPM0/STM32F407 D36A 例程, 适配本框架 module 层.
 */
#include "step_motor.h"
#include "bsp_dwt.h"
#include <stdlib.h>
#include <string.h>

static StepMotorInstance *s_inst[STEPMOTOR_CNT] = {0};
static uint8_t s_idx;

/* D36A: EN 高电平使能/锁轴 */
static void set_enable(StepMotorInstance *m, uint8_t on)
{
    HAL_GPIO_WritePin(m->cfg.en_port, m->cfg.en_pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static GPIO_PinState dir_level(const StepMotorInstance *m, int8_t dir)
{
    GPIO_PinState fwd = (m->cfg.dir_forward_level ? GPIO_PIN_SET : GPIO_PIN_RESET);
    if (dir >= 0) return fwd;
    return (fwd == GPIO_PIN_SET) ? GPIO_PIN_RESET : GPIO_PIN_SET;
}

static void set_dir(StepMotorInstance *m, int8_t dir)
{
    HAL_GPIO_WritePin(m->cfg.dir_port, m->cfg.dir_pin, dir_level(m, dir));
    m->dir = (dir >= 0) ? 1 : -1;
}

/* 把定时器计数频率统一到 1MHz, 再 ARR = 1e6 / 步进频率 - 1, CCR = 50%(一个 PWM 周期=一个微步) */
static void apply_speed(StepMotorInstance *m, float rpm)
{
    uint32_t psc = m->cfg.timer_clk_hz / 1000000U;
    if (psc) psc -= 1U;
    float sps = rpm / 60.0f * (float)m->steps_per_rev;
    if (sps < 1.0f) sps = 1.0f;
    float arrf = 1000000.0f / sps - 1.0f;
    if (arrf < 1.0f) arrf = 1.0f;
    if (arrf > 65535.0f) arrf = 65535.0f;
    uint32_t arr = (uint32_t)(arrf + 0.5f);
    __HAL_TIM_SET_PRESCALER(m->cfg.htim, psc);
    __HAL_TIM_SET_AUTORELOAD(m->cfg.htim, arr);
    __HAL_TIM_SET_COMPARE(m->cfg.htim, m->cfg.step_channel, arr / 2U);
}

StepMotorInstance *StepMotorRegister(StepMotor_Init_Config_s *cfg)
{
    if (cfg == NULL || s_idx >= STEPMOTOR_CNT)
        while (1)
            ; /* 非法配置或超过实例上限 */

    StepMotorInstance *m = (StepMotorInstance *)malloc(sizeof(StepMotorInstance));
    memset(m, 0, sizeof(StepMotorInstance));
    m->cfg = *cfg;
    if (m->cfg.microstep == 0) m->cfg.microstep = D36A_DEFAULT_MICROSTEP;
    m->steps_per_rev = (uint16_t)(200U * m->cfg.microstep);

    /* DIR/EN 配为推挽输出 (端口时钟由 CubeMX 的 MX_GPIO_Init 负责使能) */
    GPIO_InitTypeDef g = {0};
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    g.Pin = m->cfg.dir_pin; HAL_GPIO_Init(m->cfg.dir_port, &g);
    g.Pin = m->cfg.en_pin;  HAL_GPIO_Init(m->cfg.en_port,  &g);

    set_dir(m, +1);
    set_enable(m, 1); /* 默认使能锁轴 */

    /* STEP 空闲低电平: 停止 PWM, CCR 置 0 */
    __HAL_TIM_SET_COMPARE(m->cfg.htim, m->cfg.step_channel, 0);
    HAL_TIM_PWM_Stop(m->cfg.htim, m->cfg.step_channel);
    m->running = 0;
    m->target_rpm = 0.0f;

    s_inst[s_idx++] = m;
    return m;
}

void StepMotorSetSpeed(StepMotorInstance *m, float rpm, int8_t dir)
{
    if (m == NULL || rpm <= 0.0f) return;
    if (m->cfg.max_rpm > 0.0f && rpm > m->cfg.max_rpm) rpm = m->cfg.max_rpm;
    int8_t nd = (dir >= 0) ? 1 : -1;
    m->target_rpm = rpm;

    if (m->running && nd == m->dir)
    { /* 同方向: 平滑改转速, 不中断 STEP */
        apply_speed(m, rpm);
        return;
    }

    /* 换向或起步: 先停 STEP, 切 DIR, 延时 1ms(满足 D36A), 再启动 */
    HAL_TIM_PWM_Stop(m->cfg.htim, m->cfg.step_channel);
    __HAL_TIM_SET_COMPARE(m->cfg.htim, m->cfg.step_channel, 0);
    set_dir(m, nd);
    DWT_Delay(0.001f);
    apply_speed(m, rpm);
    HAL_TIM_PWM_Start(m->cfg.htim, m->cfg.step_channel);
    m->running = 1;
}

void StepMotorStop(StepMotorInstance *m)
{
    if (m == NULL) return;
    HAL_TIM_PWM_Stop(m->cfg.htim, m->cfg.step_channel);
    __HAL_TIM_SET_COMPARE(m->cfg.htim, m->cfg.step_channel, 0);
    m->running = 0;
    m->target_rpm = 0.0f;
}

void StepMotorEnable(StepMotorInstance *m)  { if (m) set_enable(m, 1); }
void StepMotorDisable(StepMotorInstance *m) { if (m) set_enable(m, 0); }
uint8_t StepMotorIsRunning(StepMotorInstance *m) { return m ? m->running : 0; }
