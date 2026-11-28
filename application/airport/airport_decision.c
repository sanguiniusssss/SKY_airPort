#include "airport_decision.h"
#include "main.h"
#include "tim.h"
#include "step_motor.h"
#include "encoder.h"

/* ============================================================================
 * 4 台带 GMR 编码器的 D36A 步进电机
 *   每台 = 1 个 StepMotorInstance(D36A STEP/DIR/EN) + 1 个 EncoderInstance(A/B/Z)
 *   两者按索引 i 配对: 第 i 台电机 <-> 第 i 路编码器
 *   引脚/定时器见 main.h 宏与 tim.h:
 *     STEP : TIM8/9/10/11 CH1 = PA5/PE6/PB8/PB9   (timer_clk 168MHz, APB2)
 *     DIR  : DIR0..3 = PB1/PB2/PB12/PB13
 *     EN   : EN0..3  = PE0/PE1/PE2/PE3 (高电平使能)
 *     编码器: TIM1/2/3/4 QEI, Z 相 Z0..3 = PB14/PB15/PD9/PD11
 * ========================================================================== */
#define AIRPORT_MOTOR_CNT 4

static StepMotorInstance *s_step[AIRPORT_MOTOR_CNT] = {0};
static EncoderInstance   *s_enc[AIRPORT_MOTOR_CNT]  = {0};

static void AirportMotorsRegister(void)
{
    /* 步进驱动配置: TIM8/9/10/11 各 CH1, 168MHz, 16 微步(3200 STEP/圈) */
    StepMotor_Init_Config_s step_cfg[AIRPORT_MOTOR_CNT] = {
        {.htim = &htim8,  .step_channel = TIM_CHANNEL_1, .timer_clk_hz = 168000000U,
         .dir_port = DIR0_GPIO_Port, .dir_pin = DIR0_Pin,
         .en_port  = EN0_GPIO_Port,  .en_pin  = EN0_Pin,
         .dir_forward_level = GPIO_PIN_RESET, .microstep = D36A_DEFAULT_MICROSTEP, .max_rpm = 120.0f},
        {.htim = &htim9,  .step_channel = TIM_CHANNEL_1, .timer_clk_hz = 168000000U,
         .dir_port = DIR1_GPIO_Port, .dir_pin = DIR1_Pin,
         .en_port  = EN1_GPIO_Port,  .en_pin  = EN1_Pin,
         .dir_forward_level = GPIO_PIN_RESET, .microstep = D36A_DEFAULT_MICROSTEP, .max_rpm = 120.0f},
        {.htim = &htim10, .step_channel = TIM_CHANNEL_1, .timer_clk_hz = 168000000U,
         .dir_port = DIR2_GPIO_Port, .dir_pin = DIR2_Pin,
         .en_port  = EN2_GPIO_Port,  .en_pin  = EN2_Pin,
         .dir_forward_level = GPIO_PIN_RESET, .microstep = D36A_DEFAULT_MICROSTEP, .max_rpm = 120.0f},
        {.htim = &htim11, .step_channel = TIM_CHANNEL_1, .timer_clk_hz = 168000000U,
         .dir_port = DIR3_GPIO_Port, .dir_pin = DIR3_Pin,
         .en_port  = EN3_GPIO_Port,  .en_pin  = EN3_Pin,
         .dir_forward_level = GPIO_PIN_RESET, .microstep = D36A_DEFAULT_MICROSTEP, .max_rpm = 120.0f},
    };

    /* 编码器配置: TIM1/2/3/4 QEI, 4096 计数/圈(1024线×4), Z 相下降沿 EXTI */
    Encoder_Init_Config_s enc_cfg[AIRPORT_MOTOR_CNT] = {
        {.htim = &htim1, .counts_per_rev = 4096, .sign = 1,
         .z_port = Z0_GPIO_Port, .z_pin = Z0_Pin, .z_exti_mode = GPIO_EXTI_MODE_FALLING},
        {.htim = &htim2, .counts_per_rev = 4096, .sign = 1,
         .z_port = Z1_GPIO_Port, .z_pin = Z1_Pin, .z_exti_mode = GPIO_EXTI_MODE_FALLING},
        {.htim = &htim3, .counts_per_rev = 4096, .sign = 1,
         .z_port = Z2_GPIO_Port, .z_pin = Z2_Pin, .z_exti_mode = GPIO_EXTI_MODE_FALLING},
        {.htim = &htim4, .counts_per_rev = 4096, .sign = 1,
         .z_port = Z3_GPIO_Port, .z_pin = Z3_Pin, .z_exti_mode = GPIO_EXTI_MODE_FALLING},
    };

    for (uint8_t i = 0; i < AIRPORT_MOTOR_CNT; i++)
    {
        s_step[i] = StepMotorRegister(&step_cfg[i]);
        s_enc[i]  = EncoderRegister(&enc_cfg[i]);
    }

    /* 注册默认使能了电机(EN 高)。若希望上电不锁轴, 可在此统一禁用: */
    // for (uint8_t i = 0; i < AIRPORT_MOTOR_CNT; i++) StepMotorDisable(s_step[i]);
}

/* 供本应用后续逻辑访问 4 台电机/编码器实例 */
StepMotorInstance *AirportGetStep(uint8_t i) { return (i < AIRPORT_MOTOR_CNT) ? s_step[i] : 0; }
EncoderInstance   *AirportGetEnc(uint8_t i)  { return (i < AIRPORT_MOTOR_CNT) ? s_enc[i]  : 0; }

/* 初始化：启动裁判系统感知(airport_dispatch) + 注册 4 台带编码器的步进电机 */
void AirportDecisionInit(void)
{
    AirportDispatchInit();
    AirportMotorsRegister();
}

/* 周期任务：刷新比赛运行态，并基于 airport_run / airport_config 做调度决策 */
void AirportDecisionTask(void)
{
    AirportDispatchUpdate(HAL_GetTick());

    /* TODO: 机场调度决策——读取 airport_run 与 airport_config
     * 1. 归属判定: 用 airport_run.outpost_R/outpost_B_HP + AirportConfig.color 定敌方前哨
     * 2. 环境判定: stage_remain_time 结合 config 的出击时限/返航余量
     * 3. 电量/增益: electricity_current + attack_buff / damage_base 测算撞击次数
     * 4. 输出: 状态机推进 quadrotorInstance_t(充电/准备/推出/飞行/收回)
     * 电机示例:  位置 = EncoderGetCount(AirportGetEnc(i));
     *            转速 = EncoderGetSpeedDps(AirportGetEnc(i), dt);
     *            StepMotorSetSpeed(AirportGetStep(i), rpm, dir);
     */
}
