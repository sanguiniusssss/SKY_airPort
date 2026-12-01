/**
 * @file step_motor.c
 * @brief D36A 步进电机**驱动**模块实现 (STEP=bsp_pwm, DIR/EN=bsp_gpio; 无 HAL, 无闭环)
 */
#include "step_motor.h"
#include "bsp_dwt.h"
#include <stdlib.h>
#include <string.h>

static StepMotorInstance *step_motor_instance[STEPMOTOR_CNT] = {0};
static uint8_t step_motor_idx;

static void set_enable(StepMotorInstance *_instance, uint8_t enable)
{
    if (enable) GPIOSet(_instance->en_gpio);
    else        GPIOReset(_instance->en_gpio);
}

static void set_direction(StepMotorInstance *_instance, int8_t direction)
{
    GPIO_PinState dir_level = (direction >= 0)
                                  ? (_instance->cfg.dir_forward_level)
                                  : (_instance->cfg.dir_forward_level ? GPIO_PIN_RESET : GPIO_PIN_SET);
    if (dir_level == GPIO_PIN_SET) GPIOSet(_instance->dir_gpio);
    else                          GPIOReset(_instance->dir_gpio);
    _instance->dir = (direction >= 0) ? 1 : -1;
}

/* 一个 PWM 周期 = 一个微步: 频率 = rpm/60*steps_per_rev, 50% 占空 */
static void apply_rpm(StepMotorInstance *_instance, float rpm)
{
    float step_freq_hz = rpm / 60.0f * (float)_instance->steps_per_rev;
    if (step_freq_hz < 0.5f) step_freq_hz = 0.5f;
    PWMSetPeriod(_instance->pwm, 1.0f / step_freq_hz);  /* 周期(秒) */
    PWMSetDutyRatio(_instance->pwm, 0.5f);
}

StepMotorInstance *StepMotorRegister(StepMotor_Init_Config_s *init_config)
{
    if (init_config == NULL || step_motor_idx >= STEPMOTOR_CNT)
        while (1)
            ; /* 非法配置或超过实例上限 */

    StepMotorInstance *_instance = (StepMotorInstance *)malloc(sizeof(StepMotorInstance));
    memset(_instance, 0, sizeof(StepMotorInstance));
    _instance->cfg = *init_config;
    if (_instance->cfg.microstep == 0) _instance->cfg.microstep = D36A_DEFAULT_MICROSTEP;
    _instance->steps_per_rev = (uint16_t)(200U * _instance->cfg.microstep);

    /* STEP: 注册 PWM 后立即停到低电平(空闲不发脉冲) */
    PWM_Init_Config_s pwm_init_config = {
        .htim = _instance->cfg.htim, .channel = _instance->cfg.step_channel,
        .period = 1.0f, .dutyratio = 0.5f, .callback = NULL, .id = NULL};
    _instance->pwm = PWMRegister(&pwm_init_config);
    PWMSetDutyRatio(_instance->pwm, 0.0f);
    PWMStop(_instance->pwm);

    /* DIR / EN: 注册 GPIO 实例(DIR/EN 作为输出已在 gpio.c 配置) */
    GPIO_Init_Config_s dir_gpio_config = {
        .GPIOx = _instance->cfg.dir_port, .GPIO_Pin = _instance->cfg.dir_pin,
        .exti_mode = GPIO_EXTI_MODE_NONE, .gpio_model_callback = NULL, .id = NULL};
    _instance->dir_gpio = GPIORegister(&dir_gpio_config);
    GPIO_Init_Config_s en_gpio_config = {
        .GPIOx = _instance->cfg.en_port, .GPIO_Pin = _instance->cfg.en_pin,
        .exti_mode = GPIO_EXTI_MODE_NONE, .gpio_model_callback = NULL, .id = NULL};
    _instance->en_gpio = GPIORegister(&en_gpio_config);

    set_direction(_instance, +1);
    set_enable(_instance, 1); /* 默认使能锁轴 */
    _instance->running = 0;
    _instance->target_rpm = 0.0f;

    step_motor_instance[step_motor_idx++] = _instance;
    return _instance;
}

void StepMotorSetSpeed(StepMotorInstance *_instance, float rpm, int8_t direction)
{
    if (_instance == NULL || rpm <= 0.0f) return;
    if (_instance->cfg.max_rpm > 0.0f && rpm > _instance->cfg.max_rpm) rpm = _instance->cfg.max_rpm;
    int8_t target_dir = (direction >= 0) ? 1 : -1;
    _instance->target_rpm = rpm;

    if (_instance->running && target_dir == _instance->dir)
    { /* 同方向: 平滑改转速 */
        apply_rpm(_instance, rpm);
        return;
    }

    /* 换向/起步: 停 STEP 拉低, 切 DIR, 延时 1ms(满足 D36A), 再启动 */
    PWMSetDutyRatio(_instance->pwm, 0.0f);
    PWMStop(_instance->pwm);
    set_direction(_instance, target_dir);
    DWT_Delay(0.001f);
    apply_rpm(_instance, rpm);
    PWMStart(_instance->pwm);
    _instance->running = 1;
}

void StepMotorStop(StepMotorInstance *_instance)
{
    if (_instance == NULL) return;
    PWMSetDutyRatio(_instance->pwm, 0.0f);
    PWMStop(_instance->pwm);
    _instance->running = 0;
    _instance->target_rpm = 0.0f;
}

void StepMotorEnable(StepMotorInstance *_instance)  { if (_instance) set_enable(_instance, 1); }
void StepMotorDisable(StepMotorInstance *_instance) { if (_instance) set_enable(_instance, 0); }
uint8_t StepMotorIsRunning(StepMotorInstance *_instance) { return _instance ? _instance->running : 0; }
