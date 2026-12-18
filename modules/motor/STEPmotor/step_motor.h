/**
 * @file step_motor.h
 * @brief D36A + GMR 编码器 步进电机模块(形式对齐 dji_motor):
 *        Init + SetRef + Enable/Disable + 全局 Control; 内含 Motor_Controller(PID) 与编码器反馈.
 *
 * 分层: 执行(STEP/DIR/EN)走 bsp_pwm/bsp_gpio; 反馈走 bsp_encoder; 控制器用 Motor_Controller_s
 *       (modules/motor/motor_def.h, 复用 controller.h PID). 控制环由 MotorControlTask 调用 StepMotorControl().
 */
#ifndef STEP_MOTOR_H
#define STEP_MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include "bsp_pwm.h"
#include "bsp_gpio.h"
#include "bsp_encoder.h"
#include "bsp_can.h"     /* motor_def.h 里的 Motor_Init_Config_s 用到 CAN_Init_Config_s */
#include "motor_def.h"   /* Motor_Controller_s / Motor_Control_Setting_s / Closeloop_Type_e */
#include "stdint.h"

#define STEPMOTOR_CNT          8
#define D36A_DEFAULT_MICROSTEP 16

/* 初始化配置: 硬件 + 编码器 + 控制器参数(三环 PID 中按需填 angle/speed) + 控制设置 */
typedef struct
{
    TIM_HandleTypeDef *htim;
    uint32_t step_channel;
    GPIO_TypeDef *dir_port;
    uint16_t      dir_pin;
    GPIO_TypeDef *en_port;
    uint16_t      en_pin;
    uint8_t  dir_forward_level;
    uint16_t microstep;
    float    max_rpm;

    Encoder_Init_Config_s encoder_config;   /* 反馈编码器配置(由 StepMotorInit 内部注册) */

    Motor_Controller_Init_s  controller_param_init_config;   /* angle/speed PID */
    Motor_Control_Setting_s  controller_setting_init_config; /* 闭环类型/方向 */
} StepMotor_Init_Config_s;

/* 反馈量 */
typedef struct
{
    float total_angle;  /* 累计角度(度) */
    float speed_dps;    /* 角速度(度/秒) */
} StepMotor_Measure_s;

typedef struct
{
    StepMotor_Init_Config_s cfg;
    StepMotor_Measure_s     measure;
    Motor_Control_Setting_s motor_settings;
    Motor_Controller_s      motor_controller;

    PWMInstance  *pwm;
    GPIOInstance *dir_gpio;
    GPIOInstance *en_gpio;
    EncoderInstance *encoder;
    uint16_t steps_per_rev;

    volatile uint8_t running;
    volatile uint8_t paused;
    uint8_t dir_pending;
    uint32_t dir_since;
    int8_t  dir;
    float   target_rpm;
    Motor_Working_Type_e stop_flag;
} StepMotorInstance;

/** @brief 注册一路步进电机，首次收到有效控制命令后由应用使能 */
StepMotorInstance *StepMotorInit(StepMotor_Init_Config_s *config);

/** @brief 设定参考值(外层闭环目标: 角度环=目标角(度), 速度环=目标角速度(dps), 开环=rpm) */
void StepMotorSetRef(StepMotorInstance *step, float ref);

/** @brief 启停/使能 */
void StepMotorEnable(StepMotorInstance *step);
void StepMotorDisable(StepMotorInstance *step);
void StepMotorStop(StepMotorInstance *step);   /* 直接停 STEP 输出(仍使能锁轴) */

/** @brief 全局控制(在 MotorControlTask 中周期调用, 对所有实例跑 PID 闭环) */
void StepMotorControl(void);

#ifdef __cplusplus
}
#endif

#endif /* STEP_MOTOR_H */
