/**
 * @file step_motor.c
 * @brief D36A 步进电机模块实现(形式对齐 dji_motor): 内含 PID 控制环 + 编码器反馈.
 *        HAL 仅经 bsp_pwm/bsp_gpio/bsp_encoder, 本文件不直接 HAL.
 */
#include "step_motor.h"
#include "bsp_dwt.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>

#define STEPMOTOR_DEFAULT_DT 0.001f

static StepMotorInstance *step_motor_instance[STEPMOTOR_CNT] = {0};
static uint8_t step_motor_idx;
static float step_motor_last_time_s;

static void set_enable(StepMotorInstance *_step, uint8_t enable)
{
    if (enable) GPIOSet(_step->en_gpio);
    else        GPIOReset(_step->en_gpio);
}

static void set_direction(StepMotorInstance *_step, int8_t direction)
{
    GPIO_PinState dir_level = (direction >= 0)
                                  ? (_step->cfg.dir_forward_level)
                                  : (_step->cfg.dir_forward_level ? GPIO_PIN_RESET : GPIO_PIN_SET);
    if (dir_level == GPIO_PIN_SET) GPIOSet(_step->dir_gpio);
    else                          GPIOReset(_step->dir_gpio);
    _step->dir = (direction >= 0) ? 1 : -1;
}

static void apply_rpm(StepMotorInstance *_step, float rpm)
{
    float step_freq_hz = rpm / 60.0f * (float)_step->steps_per_rev;
    if (step_freq_hz < 0.5f) step_freq_hz = 0.5f;
    PWMSetPeriod(_step->pwm, 1.0f / step_freq_hz);
    PWMSetDutyRatio(_step->pwm, 0.5f);
}

/* 底层输出: 直接设 STEP 速度/方向(不经 PID) */
static void step_motor_output(StepMotorInstance *_step, float rpm, int8_t direction)
{
    if (_step == NULL || rpm <= 0.0f) return;
    if (_step->cfg.max_rpm > 0.0f && rpm > _step->cfg.max_rpm) rpm = _step->cfg.max_rpm;
    int8_t target_dir = (direction >= 0) ? 1 : -1;
    _step->target_rpm = rpm;

    if (_step->running && target_dir == _step->dir)
    {
        apply_rpm(_step, rpm);
        return;
    }
    PWMSetDutyRatio(_step->pwm, 0.0f);
    PWMStop(_step->pwm);
    set_direction(_step, target_dir);
    DWT_Delay(0.001f);
    apply_rpm(_step, rpm);
    PWMStart(_step->pwm);
    _step->running = 1;
}

static void step_motor_stop_output(StepMotorInstance *_step)
{
    if (_step == NULL) return;
    PWMSetDutyRatio(_step->pwm, 0.0f);
    PWMStop(_step->pwm);
    _step->running = 0;
    _step->target_rpm = 0.0f;
}

StepMotorInstance *StepMotorInit(StepMotor_Init_Config_s *config)
{
    if (config == NULL || step_motor_idx >= STEPMOTOR_CNT)
        while (1)
            ; /* 非法配置或超过实例上限 */

    StepMotorInstance *_step = (StepMotorInstance *)malloc(sizeof(StepMotorInstance));
    memset(_step, 0, sizeof(StepMotorInstance));
    _step->cfg = *config;
    if (_step->cfg.microstep == 0) _step->cfg.microstep = D36A_DEFAULT_MICROSTEP;
    _step->steps_per_rev = (uint16_t)(200U * _step->cfg.microstep);
    _step->encoder = EncoderRegister(&_step->cfg.encoder_config); /* 内部创建反馈编码器(bsp) */

    /* 执行器: PWM + DIR/EN GPIO */
    PWM_Init_Config_s pwm_init_config = {
        .htim = _step->cfg.htim, .channel = _step->cfg.step_channel,
        .period = 1.0f, .dutyratio = 0.5f, .callback = NULL, .id = NULL};
    _step->pwm = PWMRegister(&pwm_init_config);
    PWMSetDutyRatio(_step->pwm, 0.0f);
    PWMStop(_step->pwm);

    GPIO_Init_Config_s dir_cfg = {
        .GPIOx = _step->cfg.dir_port, 
        .GPIO_Pin = _step->cfg.dir_pin,
        .exti_mode = GPIO_EXTI_MODE_NONE, 
        .gpio_model_callback = NULL, 
        .id = NULL};
    _step->dir_gpio = GPIORegister(&dir_cfg);
    GPIO_Init_Config_s en_cfg = {
        .GPIOx = _step->cfg.en_port, 
        .GPIO_Pin = _step->cfg.en_pin,
        .exti_mode = GPIO_EXTI_MODE_NONE, 
        .gpio_model_callback = NULL, 
        .id = NULL};
    _step->en_gpio = GPIORegister(&en_cfg);

    /* 控制器: 角度/速度环 PID(用框架 PID) */
    _step->motor_settings = config->controller_setting_init_config;
    PIDInit(&_step->motor_controller.angle_PID, &config->controller_param_init_config.angle_PID);
    PIDInit(&_step->motor_controller.speed_PID, &config->controller_param_init_config.speed_PID);
    _step->motor_controller.pid_ref = 0.0f;

    set_direction(_step, +1);
    set_enable(_step, 1);
    _step->stop_flag = MOTOR_ENALBED;
    _step->running   = 0;
    _step->target_rpm = 0.0f;

    step_motor_instance[step_motor_idx++] = _step;
    return _step;
}

void StepMotorSetRef(StepMotorInstance *_step, float ref)
{
    if (_step == NULL) return;
    _step->motor_controller.pid_ref = ref;
}

void StepMotorEnable(StepMotorInstance *_step)
{
    if (_step == NULL) return;
    _step->stop_flag = MOTOR_ENALBED;
    set_enable(_step, 1);
}

void StepMotorDisable(StepMotorInstance *_step)
{
    if (_step == NULL) return;
    _step->stop_flag = MOTOR_STOP;
    step_motor_stop_output(_step);
    set_enable(_step, 0);
}

void StepMotorStop(StepMotorInstance *_step)
{
    if (_step == NULL) return;
    step_motor_stop_output(_step);
}

void StepMotorControl(void)
{
    float now_s = DWT_GetTimeline_s();
    float dt = now_s - step_motor_last_time_s;
    step_motor_last_time_s = now_s;
    if (dt <= 0.0f || dt > 0.1f) dt = STEPMOTOR_DEFAULT_DT;

    for (uint8_t i = 0; i < step_motor_idx; i++)
    {
        StepMotorInstance *_step = step_motor_instance[i];
        if (_step->stop_flag == MOTOR_STOP)
        {
            step_motor_stop_output(_step);
            continue;
        }
        if (_step->encoder == NULL) continue; /* 无反馈: 仅开环无法闭环 */

        /* 反馈 */
        float fb_angle = EncoderGetAngle(_step->encoder);
        float fb_speed = EncoderGetSpeedDps(_step->encoder, dt);
        if (_step->motor_settings.feedback_reverse_flag == FEEDBACK_DIRECTION_REVERSE)
        {
            fb_angle = -fb_angle;
            fb_speed = -fb_speed;
        }
        _step->measure.total_angle = fb_angle;
        _step->measure.speed_dps   = fb_speed;

        /* 单环/串级: angle->speed->rpm */
        float rpm_cmd = 0.0f;
        Closeloop_Type_e outer = _step->motor_settings.outer_loop_type;
        if (outer == ANGLE_LOOP)
        {
            float speed_ref = PIDCalculate(&_step->motor_controller.angle_PID, fb_angle, _step->motor_controller.pid_ref);
            if (_step->motor_settings.close_loop_type & SPEED_LOOP)
                rpm_cmd = PIDCalculate(&_step->motor_controller.speed_PID, fb_speed, speed_ref);
            else
                rpm_cmd = speed_ref;
        }
        else if (outer == SPEED_LOOP)
        {
            rpm_cmd = PIDCalculate(&_step->motor_controller.speed_PID, fb_speed, _step->motor_controller.pid_ref);
        }
        else /* OPEN_LOOP: pid_ref 直接当 rpm */
        {
            rpm_cmd = _step->motor_controller.pid_ref;
        }

        int8_t direction = (rpm_cmd >= 0.0f) ? 1 : -1;
        if (_step->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE) direction = -direction;

        step_motor_output(_step, fabsf(rpm_cmd), direction);
    }
}
