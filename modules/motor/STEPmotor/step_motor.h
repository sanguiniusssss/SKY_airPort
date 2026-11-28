/**
 * @file step_motor.h
 * @brief D36A + MS42CG(GMR编码器) 步进电机驱动模块
 *
 * 参考: WHEELTEC MSPM0G3507 / STM32F407 D36A 例程.
 *
 * 每路控制信号:
 *   STEP : 定时器 PWM/OC 输出, 每个脉冲走一个微步
 *   DIR  : GPIO, 方向电平 (仅在 STEP 停止时改变)
 *   EN   : GPIO, 高电平使能/锁轴 (D36A)
 *
 * 微步由 D36A 拨码决定, 默认 16 微步 => 200 * 16 = 3200 STEP/圈.
 *
 * 使用前提:
 *   - 每路 STEP 对应一个定时器通道, 需先在 CubeMX 中把该 TIM 配为 PWM Generation,
 *     并保证 DIR/EN 引脚所在端口时钟已使能; 本模块运行期改 PSC/ARR/CCR 调速,
 *     TIM 的 HAL_TIM_PWM_Init 由 CubeMX 生成的 MX_TIMx_Init 完成.
 *   - 本驱动只做开环速度/方向控制; 位置闭环与编码器(ABZ/PWM)读取属于 encoder 模块.
 *
 * 代码风格遵循本框架 module 层: 实例化 + 配置结构体 + 注册.
 */
#ifndef STEP_MOTOR_H
#define STEP_MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

#define STEPMOTOR_CNT          8      // 最多步进电机实例数
#define D36A_DEFAULT_MICROSTEP 16     // D36A 默认细分(与拨码一致)

/* 单路步进电机初始化配置 */
typedef struct
{
    TIM_HandleTypeDef *htim;        // STEP 生成定时器句柄(已由 CubeMX 配为 PWM)
    uint32_t step_channel;          // STEP 使用的 TIM 通道, 如 TIM_CHANNEL_1
    uint32_t timer_clk_hz;          // 该定时器计数时钟(Hz): F407 APB2 timer=168M, APB1 timer=84M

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
    uint16_t steps_per_rev;         // 200 * microstep
    volatile uint8_t running;       // 1: 正在输出 STEP
    int8_t  dir;                    // +1 正 / -1 反
    float   target_rpm;             // 最近设定转速(绝对值)
} StepMotorInstance;

/** @brief 注册一路步进电机, 默认使能(EN有效)且 STEP 停止(低电平) */
StepMotorInstance *StepMotorRegister(StepMotor_Init_Config_s *cfg);

/** @brief 设定转速与方向(开环连续转动). rpm<=0 不动作 */
void StepMotorSetSpeed(StepMotorInstance *m, float rpm, int8_t dir);

/** @brief 停止输出 STEP (仍保持使能/锁轴; 断电请用 StepMotorDisable) */
void StepMotorStop(StepMotorInstance *m);

/** @brief 使能 / 断开 D36A */
void StepMotorEnable(StepMotorInstance *m);
void StepMotorDisable(StepMotorInstance *m);

/** @brief 是否正在输出 STEP */
uint8_t StepMotorIsRunning(StepMotorInstance *m);

#ifdef __cplusplus
}
#endif

#endif /* STEP_MOTOR_H */
