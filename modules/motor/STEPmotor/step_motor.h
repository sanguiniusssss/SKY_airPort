/**
 * @file step_motor.h
 * @brief D36A + MS42CG(GMR编码器) 步进电机**驱动**模块(纯执行器, 无闭环)
 *
 * 分层: 不直接调用 HAL —— STEP 走 bsp_pwm, DIR/EN 走 bsp_gpio.
 *       闭环(PID/位置)在 app 层(airport_motor)完成, 本模块只负责发 STEP/设方向/使能.
 *
 *    STEP : bsp_pwm 方波, 一个 PWM 周期 = 一个微步
 *    DIR  : bsp_gpio 输出, 方向(仅 STEP 停止时改变)
 *    EN   : bsp_gpio 输出, 高电平使能/锁轴 (D36A)
 *    微步: D36A 拨码决定, 默认 16 微步 => 200*16 = 3200 STEP/圈
 */
#ifndef STEP_MOTOR_H
#define STEP_MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include "bsp_pwm.h"    /* PWMInstance */
#include "bsp_gpio.h"   /* GPIOInstance, GPIO_EXTI_MODE_e */

#define STEPMOTOR_CNT          8      // 最多步进电机实例数
#define D36A_DEFAULT_MICROSTEP 16     // D36A 默认细分(与拨码一致)

/* 单路步进电机初始化配置 */
typedef struct
{
    TIM_HandleTypeDef *htim;        // STEP 生成定时器句柄(已由 CubeMX 配为 PWM)
    uint32_t step_channel;          // STEP 使用的 TIM 通道, 如 TIM_CHANNEL_1

    GPIO_TypeDef *dir_port;         // 方向引脚
    uint16_t      dir_pin;
    GPIO_TypeDef *en_port;          // 使能引脚(D36A 高电平使能)
    uint16_t      en_pin;

    uint8_t  dir_forward_level;     // 正转(+方向)对应 DIR 电平: GPIO_PIN_SET / GPIO_PIN_RESET
    uint16_t microstep;             // 细分, 传 0 用 D36A_DEFAULT_MICROSTEP
    float    max_rpm;               // 速度限幅(RPM), <=0 不限
} StepMotor_Init_Config_s;

typedef struct
{
    StepMotor_Init_Config_s cfg;
    uint16_t       steps_per_rev;   // 200 * microstep
    PWMInstance   *pwm;             // STEP PWM 实例(bsp_pwm)
    GPIOInstance  *dir_gpio;        // DIR(bsp_gpio)
    GPIOInstance  *en_gpio;         // EN(bsp_gpio)

    volatile uint8_t running;       // 1: 正在输出 STEP
    int8_t         dir;             // +1 正 / -1 反
    float          target_rpm;      // 最近设定转速(绝对值)
} StepMotorInstance;

/** @brief 注册一路步进电机, 默认使能(EN有效)且 STEP 停止(低电平) */
StepMotorInstance *StepMotorRegister(StepMotor_Init_Config_s *init_config);

/** @brief 设定转速与方向(开环连续转动). rpm<=0 不动作 */
void StepMotorSetSpeed(StepMotorInstance *_instance, float rpm, int8_t direction);

/** @brief 停止输出 STEP (仍保持使能/锁轴; 断电请用 StepMotorDisable) */
void StepMotorStop(StepMotorInstance *_instance);

/** @brief 使能 / 断开 D36A */
void StepMotorEnable(StepMotorInstance *_instance);
void StepMotorDisable(StepMotorInstance *_instance);

/** @brief 是否正在输出 STEP */
uint8_t StepMotorIsRunning(StepMotorInstance *_instance);

#ifdef __cplusplus
}
#endif

#endif /* STEP_MOTOR_H */
