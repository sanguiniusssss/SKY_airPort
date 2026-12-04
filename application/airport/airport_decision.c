/**
 * @file airport_decision.c
 * @brief 机场**电机控制**应用(只做电机, 仿 chassis.c): 4 台带编码器步进电机的角度闭环.
 *        电机执行/反馈=PID(StepMotorInit 内部), 此处只: 取命令 -> SetRef, 发反馈.
 */
#include "airport_decision.h"
#include "main.h"
#include "tim.h"
#include "step_motor.h"
#include "bsp_encoder.h"
#include "message_center.h"
#include "cmsis_os.h"
#include <math.h>

#define AIRPORT_ENCODER_CPR 4096      // 编码器每圈计数(1024线×4)
#define AIRPORT_MAX_RPM     120.0f    // 电机速度/输出限幅
#define AIRPORT_POS_TOL_DEG 0.5f      // 到位容差(度)

/* ---- 电机测试: 让电机0 正向持续旋转(测完改 0 恢复正常) ---- */
#define AIRPORT_MOTOR_TEST_SPIN 1     // 1=测试(电机0持续正转), 0=正常
#define AIRPORT_MOTOR_TEST_RPM  8.0f // 测试转速(rpm); 若方向反了改成负值

/* 机场电机应用包含的模块与信息存储 */
static StepMotorInstance *airport_step[AIRPORT_MOTOR_CNT];   // 4 台步进电机
static float              airport_target_degree[AIRPORT_MOTOR_CNT];

/* 与调度 app 交互 */
static Publisher_t          *airport_motor_pub;
static Subscriber_t         *airport_motor_sub;
static Airport_Motor_Cmd_s   airport_motor_cmd;   // 订阅到的命令
static Airport_Motor_Feed_s  airport_motor_feed;  // 发布的反馈

/* 初始化 4 台步进电机(复用一份配置, 逐台改引脚; 无循环) */
static void AirportMotorInit()
{
    StepMotor_Init_Config_s step_config =
    {
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 1.0f, 
                .Ki = 0.0f, 
                .Kd = 0.0f,
                .MaxOut = AIRPORT_MAX_RPM, 
                .DeadBand = 0.0f,
                .Improve = PID_Integral_Limit, 
                .IntegralLimit = AIRPORT_MAX_RPM,
            },
        },
        .encoder_config = {
            .counts_per_rev = AIRPORT_ENCODER_CPR, 
            .sign = 1, 
            .z_exti_mode = GPIO_EXTI_MODE_FALLING
        },
        .controller_setting_init_config = {
            .outer_loop_type = ANGLE_LOOP, 
            .close_loop_type = ANGLE_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, 
            .feedback_reverse_flag = FEEDBACK_DIRECTION_NORMAL,
            .angle_feedback_source = MOTOR_FEED, 
            .speed_feedback_source = MOTOR_FEED,
            .feedforward_flag = FEEDFORWARD_NONE,
        },
        .step_channel = TIM_CHANNEL_1,
        .dir_forward_level = GPIO_PIN_RESET, 
        .microstep = D36A_DEFAULT_MICROSTEP, 
        .max_rpm = AIRPORT_MAX_RPM,
    };

    // 电机0: TIM8_CH3(PC8) / DIR0 / EN0 / 编码器TIM1 / Z0
    step_config.htim = &htim8;
    step_config.step_channel = TIM_CHANNEL_3;
    step_config.dir_port = DIR0_GPIO_Port;
    step_config.dir_pin = DIR0_Pin;
    step_config.en_port  = EN0_GPIO_Port;  
    step_config.en_pin  = EN0_Pin;
    step_config.encoder_config.htim = &htim1;
    step_config.encoder_config.z_port = Z0_GPIO_Port; 
    step_config.encoder_config.z_pin = Z0_Pin;
    airport_step[0] = StepMotorInit(&step_config);

    // 电机1: TIM9_CH2(PE6) / DIR1 / EN1 / 编码器TIM2 / Z1
    step_config.htim = &htim9;
    step_config.step_channel = TIM_CHANNEL_2;
    step_config.dir_port = DIR1_GPIO_Port;
    step_config.dir_pin = DIR1_Pin;
    step_config.en_port  = EN1_GPIO_Port;  
    step_config.en_pin  = EN1_Pin;
    step_config.encoder_config.htim = &htim2;
    step_config.encoder_config.z_port = Z1_GPIO_Port; 
    step_config.encoder_config.z_pin = Z1_Pin;
    airport_step[1] = StepMotorInit(&step_config);

    // 电机2: TIM10_CH1(PB8) / DIR2 / EN2 / 编码器TIM3 / Z2
    step_config.htim = &htim10;
    step_config.step_channel = TIM_CHANNEL_1;
    step_config.dir_port = DIR2_GPIO_Port;
    step_config.dir_pin = DIR2_Pin;
    step_config.en_port  = EN2_GPIO_Port;  
    step_config.en_pin  = EN2_Pin;
    step_config.encoder_config.htim = &htim3;
    step_config.encoder_config.z_port = Z2_GPIO_Port; 
    step_config.encoder_config.z_pin = Z2_Pin;
    airport_step[2] = StepMotorInit(&step_config);

    // 电机3: TIM11_CH1(PB9) / DIR3 / EN3 / 编码器TIM4 / Z3
    step_config.htim = &htim11;
    step_config.step_channel = TIM_CHANNEL_1;
    step_config.dir_port = DIR3_GPIO_Port;
    step_config.dir_pin = DIR3_Pin;
    step_config.en_port  = EN3_GPIO_Port;  
    step_config.en_pin  = EN3_Pin;
    step_config.encoder_config.htim = &htim4;
    step_config.encoder_config.z_port = Z3_GPIO_Port; 
    step_config.encoder_config.z_pin = Z3_Pin;
    airport_step[3] = StepMotorInit(&step_config);

    airport_target_degree[0] = airport_target_degree[1] = airport_target_degree[2] = airport_target_degree[3] = 0.0f;

#if AIRPORT_MOTOR_TEST_SPIN
    // 测试: 全部改为开环(SetRef 视为目标 rpm), 便于电机0 持续旋转、其余给 0
    airport_step[0]->motor_settings.outer_loop_type = OPEN_LOOP;
    airport_step[1]->motor_settings.outer_loop_type = OPEN_LOOP;
    airport_step[2]->motor_settings.outer_loop_type = OPEN_LOOP;
    airport_step[3]->motor_settings.outer_loop_type = OPEN_LOOP;
#endif
}

void AirportDecisionInit()
{
    AirportMotorInit();

    // 订阅电机命令 / 发布电机反馈
    airport_motor_sub = SubRegister("airport_motor_cmd", sizeof(Airport_Motor_Cmd_s));
    airport_motor_pub = PubRegister("airport_motor_feed", sizeof(Airport_Motor_Feed_s));
}

/* 电机控制核心任务: 取命令 -> SetRef -> 发反馈 */
void AirportDecisionTask()
{
    // 1) 取电机命令(无新消息则保持上次)
    SubGetMessage(airport_motor_sub, &airport_motor_cmd);

#if AIRPORT_MOTOR_TEST_SPIN
    // 测试: 电机0 正向持续旋转(开环 rpm), 其余给 0(停); 忽略调度命令
    StepMotorSetRef(airport_step[0], AIRPORT_MOTOR_TEST_RPM);
    StepMotorSetRef(airport_step[1], 0.0f);
    StepMotorSetRef(airport_step[2], 0.0f);
    StepMotorSetRef(airport_step[3], 0.0f);
    airport_target_degree[0] = EncoderGetAngle(airport_step[0]->encoder); // 供反馈
#else
    // 2) 施加到 4 台电机(停止 或 设定目标角)
    for (uint8_t i = 0; i < AIRPORT_MOTOR_CNT; i++)
    {
        if (airport_motor_cmd.stop)
        {
            StepMotorStop(airport_step[i]);
            airport_target_degree[i] = EncoderGetAngle(airport_step[i]->encoder); // 目标=当前
        }
        else
        {
            airport_target_degree[i] = airport_motor_cmd.target_deg[i];
            StepMotorSetRef(airport_step[i], airport_target_degree[i]);
        }
    }
#endif

    // 3) 反馈
    for (uint8_t i = 0; i < AIRPORT_MOTOR_CNT; i++)
    {
        float angle = EncoderGetAngle(airport_step[i]->encoder);
        airport_motor_feed.angle_deg[i] = angle;
        airport_motor_feed.at_target[i] =
            (fabsf(airport_target_degree[i] - angle) <= AIRPORT_POS_TOL_DEG) ? 1 : 0;
    }
    PubPushMessage(airport_motor_pub, &airport_motor_feed);

    // 电机 PID 闭环由 MotorControlTask 的 StepMotorControl() 执行(见 motor_task.c)
}
