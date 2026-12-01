/**
 * @file airport_decision.c
 * @brief 机场应用(单文件, 仿 chassis.c 组织): Init + 单一 AirportDecisionTask 总入口.
 *        内部包含: 4 台带编码器步进电机的位置环(复用框架 PID)、8 路停机位开关、
 *        飞机实例与派单调度(移植 tools/airport.py 的 plan_missions 主干).
 */
#include "airport_decision.h"
#include "main.h"
#include "tim.h"
#include "step_motor.h"
#include "encoder.h"
#include "controller.h"   /* 框架 PID */
#include "pad_switch.h"
#include "cmsis_os.h"
#include <math.h>

/* ============================ 参数 ============================ */
/* 电机 */
#define AIRPORT_MOTOR_CNT      4
#define AIRPORT_ENCODER_CPR    4096        /* 编码器每圈计数(1024线×4) */
#define AIRPORT_MAX_RPM        120.0f      /* 速度/输出限幅 */
#define AIRPORT_MIN_RPM        2.0f        /* 低速防失步 */
#define AIRPORT_POS_TOL_DEG    0.5f        /* 到位容差(度) */
#define AIRPORT_PUSHOUT_DEG    30.0f       /* 停机机构推出到起飞位的角度(占位, 待标定) */
/* 派单 */
#define AIRPORT_DRONE_CNT      4
#define AIRPORT_READY_BATTERY_PCT 90       /* 可派电量下限 % */
#define AIRPORT_FULL_BATTERY_PCT  95       /* 打 2 次所需满电 % */
#define AIRPORT_RESERVE_DRONES    1        /* 至少留 1 架守家 */

/* ============================ 实例 ============================ */
/* 电机实例: 执行器 + 反馈 + 位置环 PID */
typedef struct
{
    StepMotorInstance *step;
    EncoderInstance   *encoder;
    PIDInstance        position_pid;
    float              target_degree;
    uint8_t            moving;
    uint8_t            at_target;
} AirportMotor_t;

static AirportMotor_t        airport_motor[AIRPORT_MOTOR_CNT];
static AirportDrone_t        airport_drone[AIRPORT_DRONE_CNT];
static PadSwitchInstance    *airport_pad_switch[PAD_SWITCH_CNT];

static struct
{
    int8_t   target_pos;   /* -1: 无目标 */
    uint16_t target_h;
    uint8_t  next_sector;
    uint8_t  next_layer;
    uint8_t  next_slot;
    uint32_t wave;
} plan = {.target_pos = -1};

/* ============================ 电机(PID 位置环) ============================ */
static void AirportMotorInit(void)
{
    StepMotor_Init_Config_s step_config[AIRPORT_MOTOR_CNT] =
    {
        {.htim = &htim8, .step_channel = TIM_CHANNEL_1, .dir_port = DIR0_GPIO_Port, .dir_pin = DIR0_Pin,
         .en_port = EN0_GPIO_Port, .en_pin = EN0_Pin, .dir_forward_level = GPIO_PIN_RESET, .microstep = D36A_DEFAULT_MICROSTEP, .max_rpm = AIRPORT_MAX_RPM},
        {.htim = &htim9, .step_channel = TIM_CHANNEL_1, .dir_port = DIR1_GPIO_Port, .dir_pin = DIR1_Pin,
         .en_port = EN1_GPIO_Port, .en_pin = EN1_Pin, .dir_forward_level = GPIO_PIN_RESET, .microstep = D36A_DEFAULT_MICROSTEP, .max_rpm = AIRPORT_MAX_RPM},
        {.htim = &htim10, .step_channel = TIM_CHANNEL_1, .dir_port = DIR2_GPIO_Port, .dir_pin = DIR2_Pin,
         .en_port = EN2_GPIO_Port, .en_pin = EN2_Pin, .dir_forward_level = GPIO_PIN_RESET, .microstep = D36A_DEFAULT_MICROSTEP, .max_rpm = AIRPORT_MAX_RPM},
        {.htim = &htim11, .step_channel = TIM_CHANNEL_1, .dir_port = DIR3_GPIO_Port, .dir_pin = DIR3_Pin,
         .en_port = EN3_GPIO_Port, .en_pin = EN3_Pin, .dir_forward_level = GPIO_PIN_RESET, .microstep = D36A_DEFAULT_MICROSTEP, .max_rpm = AIRPORT_MAX_RPM},
    };
    Encoder_Init_Config_s encoder_config[AIRPORT_MOTOR_CNT] =
    {
        {.htim = &htim1, .counts_per_rev = AIRPORT_ENCODER_CPR, .sign = 1, .z_port = Z0_GPIO_Port, .z_pin = Z0_Pin, .z_exti_mode = GPIO_EXTI_MODE_FALLING},
        {.htim = &htim2, .counts_per_rev = AIRPORT_ENCODER_CPR, .sign = 1, .z_port = Z1_GPIO_Port, .z_pin = Z1_Pin, .z_exti_mode = GPIO_EXTI_MODE_FALLING},
        {.htim = &htim3, .counts_per_rev = AIRPORT_ENCODER_CPR, .sign = 1, .z_port = Z2_GPIO_Port, .z_pin = Z2_Pin, .z_exti_mode = GPIO_EXTI_MODE_FALLING},
        {.htim = &htim4, .counts_per_rev = AIRPORT_ENCODER_CPR, .sign = 1, .z_port = Z3_GPIO_Port, .z_pin = Z3_Pin, .z_exti_mode = GPIO_EXTI_MODE_FALLING},
    };
    PID_Init_Config_s pid_config =
    {
        .Kp = 2.0f, .Ki = 0.0f, .Kd = 0.0f,
        .MaxOut = AIRPORT_MAX_RPM, .DeadBand = 0.0f,
        .Improve = PID_Integral_Limit, .IntegralLimit = AIRPORT_MAX_RPM,
        .CoefA = 0.0f, .CoefB = 0.0f, .Output_LPF_RC = 0.0f, .Derivative_LPF_RC = 0.0f,
        .Kf = 0.0f, .Ref_FF = NULL,
    };

    for (uint8_t i = 0; i < AIRPORT_MOTOR_CNT; i++)
    {
        airport_motor[i].encoder = EncoderRegister(&encoder_config[i]);
        airport_motor[i].step    = StepMotorRegister(&step_config[i]);
        PIDInit(&airport_motor[i].position_pid, &pid_config);
        airport_motor[i].target_degree = 0.0f;
        airport_motor[i].moving        = 0;
        airport_motor[i].at_target     = 0;
    }
}

static void AirportMotorMoveTo(uint8_t index, float target_degree)
{
    if (index >= AIRPORT_MOTOR_CNT) return;
    airport_motor[index].target_degree = target_degree;
    airport_motor[index].at_target     = 0;
    airport_motor[index].moving        = 1;
}

static void AirportMotorStop(uint8_t index)
{
    if (index >= AIRPORT_MOTOR_CNT) return;
    StepMotorStop(airport_motor[index].step);
    airport_motor[index].moving    = 0;
    airport_motor[index].at_target = 0;
}

/* 位置环: PID(位置) -> 步进速度; 到容差停并置到位 */
static void AirportMotorUpdate(void)
{
    for (uint8_t i = 0; i < AIRPORT_MOTOR_CNT; i++)
    {
        AirportMotor_t *motor = &airport_motor[i];
        if (!motor->moving) continue;

        float measure_degree = EncoderGetAngle(motor->encoder);
        if (fabsf(motor->target_degree - measure_degree) <= AIRPORT_POS_TOL_DEG)
        {
            StepMotorStop(motor->step);
            motor->moving    = 0;
            motor->at_target = 1;
            continue;
        }
        float output_rpm = PIDCalculate(&motor->position_pid, measure_degree, motor->target_degree);
        float rpm = fabsf(output_rpm);
        if (rpm < AIRPORT_MIN_RPM) rpm = AIRPORT_MIN_RPM;
        if (rpm > AIRPORT_MAX_RPM) rpm = AIRPORT_MAX_RPM;
        StepMotorSetSpeed(motor->step, rpm, (output_rpm >= 0.0f) ? +1 : -1);
    }
}

/* ============================ 开关 / 飞机 ============================ */
/* 8 路开关: [2*pad]=降落检测, [2*pad+1]=到位; 上拉, 开关接地=低有效(active_level=0) */
static void AirportPadSwitchInit(void)
{
    PadSwitch_Init_Config_s switch_config[PAD_SWITCH_CNT] =
    {
        {SW0_GPIO_Port, SW0_Pin, 0, 3}, {SW1_GPIO_Port, SW1_Pin, 0, 3},
        {SW2_GPIO_Port, SW2_Pin, 0, 3}, {SW3_GPIO_Port, SW3_Pin, 0, 3},
        {SW4_GPIO_Port, SW4_Pin, 0, 3}, {SW5_GPIO_Port, SW5_Pin, 0, 3},
        {SW6_GPIO_Port, SW6_Pin, 0, 3}, {SW7_GPIO_Port, SW7_Pin, 0, 3},
    };
    for (uint8_t i = 0; i < PAD_SWITCH_CNT; i++)
        airport_pad_switch[i] = PadSwitchRegister(&switch_config[i]);
}

static void AirportDroneInit(void)
{
    for (uint8_t i = 0; i < AIRPORT_DRONE_CNT; i++)
    {
        airport_drone[i].drone_id    = i;
        airport_drone[i].pad_id      = i;
        airport_drone[i].state       = AIRPORT_DRONE_READY; /* 骨架: 先置 READY; 实机经通信进入 CHARGING */
        airport_drone[i].battery_pct = 100;
        airport_drone[i].mission_id  = 0;
        airport_drone[i].sortie_id   = 0;
    }
}

/* 用降落开关推进状态: 飞行中飞机落下 -> CHARGING(待充电) */
static void AirportUpdateDroneStates(void)
{
    for (uint8_t pad = 0; pad < AIRPORT_DRONE_CNT; pad++)
        if (PadSwitchIsActive(airport_pad_switch[2 * pad]) && airport_drone[pad].state == AIRPORT_DRONE_FLYING)
            airport_drone[pad].state = AIRPORT_DRONE_CHARGING;
}

/* ============================ 派单调度 ============================ */
static void AirportCancelUnlaunched(void)
{
    for (uint8_t i = 0; i < AIRPORT_DRONE_CNT; i++)
        if (airport_drone[i].state == AIRPORT_DRONE_PUSHOUT) /* ARMED/PUSHOUT: 已派未飞, 可取消 */
        {
            airport_drone[i].state      = AIRPORT_DRONE_READY;
            airport_drone[i].mission_id = 0;
            AirportMotorStop(airport_drone[i].pad_id);
        }
}

static void AirportAssignDrone(AirportDrone_t *drone, uint8_t target_pos, uint8_t attempts)
{
    static uint32_t mission_seq = 0;
    mission_seq++;

    drone->sortie_id++;
    drone->mission_id = mission_seq;
    drone->state      = AIRPORT_DRONE_PUSHOUT;

    MissionAssign_t *mission = &drone->mission;
    mission->mission_id          = mission_seq;
    mission->sortie_id           = drone->sortie_id;
    mission->drone_id            = drone->drone_id;
    mission->target_pos          = target_pos;
    mission->max_attempts        = attempts;
    mission->approach_sector     = plan.next_sector++ % 4;
    mission->altitude_layer      = plan.next_layer++ % 4;
    mission->launch_slot         = plan.next_slot++;
    mission->return_deadline_s   = 28;
    mission->min_battery_pct     = 25;
    mission->abort_mask          = 0x00FF;
    mission->post_destroy_action = 0;
    mission->landing_pad         = drone->pad_id;
    mission->target_xyz_mm[0] = mission->target_xyz_mm[1] = mission->target_xyz_mm[2] = 0; /* TODO 前哨坐标(毫米) */

    AirportMotorMoveTo(drone->pad_id, AIRPORT_PUSHOUT_DEG); /* 推出到起飞位 */
    /* TODO: aircraft_comm 下发任务单; 起飞检测后置 FLYING */
}

static void AirportPlanMissions(void)
{
    const AirportAnalysis_t *analysis = AirportDispatchGetAnalysis();
    const AirportRun_t      *run      = AirportDispatchGetRun();
    const AirportConfig_t   *config   = AirportDispatchGetConfig();

    if (analysis == NULL || !analysis->has_target || !analysis->can_attack_now)
    {
        AirportCancelUnlaunched();
        plan.target_pos = -1;
        plan.target_h   = 0;
        return;
    }

    if ((int8_t)analysis->target_pos != plan.target_pos || analysis->hits_remaining != plan.target_h)
        AirportCancelUnlaunched();
    plan.target_pos = (int8_t)analysis->target_pos;
    plan.target_h   = analysis->hits_remaining;

    AirportDrone_t *usable[AIRPORT_DRONE_CNT];
    uint8_t usable_num = 0;
    for (uint8_t i = 0; i < AIRPORT_DRONE_CNT; i++)
        if (airport_drone[i].state == AIRPORT_DRONE_READY && airport_drone[i].battery_pct >= AIRPORT_READY_BATTERY_PCT)
            usable[usable_num++] = &airport_drone[i];
    if (usable_num <= AIRPORT_RESERVE_DRONES) return;
    uint8_t dispatchable = usable_num - AIRPORT_RESERVE_DRONES;

    uint16_t h = analysis->hits_remaining;
    uint8_t  count, attempts;
    if (h <= 1) { count = 1; attempts = 2; }
    else if (h == 2)
    {
        uint8_t ample = (run->stage_remain_time > (2 * config->sortie_max_s + config->return_margin_s)) ? 1 : 0;
        count    = ample ? 1 : 2;
        attempts = ample ? 2 : 1;
    }
    else
    {
        uint8_t need = (uint8_t)((h + 1) / 2);
        count    = (need < dispatchable) ? need : dispatchable;
        attempts = 2;
    }
    if (count > dispatchable) count = dispatchable;

    for (uint8_t j = 0; j < count; j++)
    {
        uint8_t drone_attempts = (usable[j]->battery_pct >= AIRPORT_FULL_BATTERY_PCT) ? attempts : 1;
        AirportAssignDrone(usable[j], (uint8_t)analysis->target_pos, drone_attempts);
    }
    if (count) plan.wave++;
}

/* ============================ 对外: Init + 单一 Task ============================ */
void AirportDecisionInit(void)
{
    AirportDispatchInit();
    AirportMotorInit();
    AirportPadSwitchInit();
    AirportDroneInit();
}

void AirportDecisionTask(void)
{
    /* 时间基准用 RTOS 节拍(1 tick = 1ms) */
    AirportDispatchUpdate(osKernelSysTick());

    PadSwitchScan();
    AirportUpdateDroneStates();
    AirportMotorUpdate();
    AirportPlanMissions();
}
