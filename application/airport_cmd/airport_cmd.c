/**
 * @file airport_cmd.c
 * @brief 机场调度应用实现: 裁判分析+派单+飞机状态机+开关; 通过 message_center 驱动电机 app.
 */
#include "airport_cmd.h"
#include "main.h"
#include "pad_switch.h"
#include "message_center.h"
#include "cmsis_os.h"

/* 根据需求(2027_field 交接文档)与实机标定给出的参数 */
#define AIRPORT_PUSHOUT_DEG        30.0f    // 停机机构推出到起飞位的角度(占位, 待标定)
#define AIRPORT_READY_BATTERY_PCT  90       // 可派电量下限 %
#define AIRPORT_FULL_BATTERY_PCT   95       // 打 2 次所需满电 %
#define AIRPORT_RESERVE_DRONES     1        // 至少留 1 架守家

/* 机场调度应用包含的模块与信息存储 */
static AirportDrone_t     airport_drone[AIRPORT_DRONE_CNT];
static PadSwitchInstance *airport_pad_switch[PAD_SWITCH_CNT];
static float              airport_target_degree[AIRPORT_MOTOR_CNT]; // 期望电机目标角(发给电机 app)

static struct
{
    int8_t   target_pos;
    uint16_t target_h;
    uint8_t  next_sector;
    uint8_t  next_layer;
    uint8_t  next_slot;
    uint32_t wave;
} plan = {.target_pos = -1};

/* 消息 */
static Publisher_t          *airport_pub;          // 对外状态 "airport_feed"
static Subscriber_t         *airport_sub;          // 外部命令 "airport_cmd"
static Airport_Ctrl_Cmd_s    airport_cmd_recv = {.work_mode = AIRPORT_MODE_AUTO};
static Airport_Upload_Data_s airport_feedback_data;

static Publisher_t          *airport_motor_cmd_pub; // 给电机 app 的命令
static Subscriber_t         *airport_motor_feed_sub;// 电机 app 的反馈
static Airport_Motor_Cmd_s   airport_motor_cmd;
static Airport_Motor_Feed_s  airport_motor_feed;

/* ---------------- 开关 / 飞机 ---------------- */
static void AirportPadSwitchInit()
{
    PadSwitch_Init_Config_s switch_config = {.GPIOx = GPIOE, .active_level = 0, .debounce_count = 3};

    switch_config.GPIO_Pin = SW0_Pin; airport_pad_switch[0] = PadSwitchRegister(&switch_config);
    switch_config.GPIO_Pin = SW1_Pin; airport_pad_switch[1] = PadSwitchRegister(&switch_config);
    switch_config.GPIO_Pin = SW2_Pin; airport_pad_switch[2] = PadSwitchRegister(&switch_config);
    switch_config.GPIO_Pin = SW3_Pin; airport_pad_switch[3] = PadSwitchRegister(&switch_config);
    switch_config.GPIO_Pin = SW4_Pin; airport_pad_switch[4] = PadSwitchRegister(&switch_config);
    switch_config.GPIO_Pin = SW5_Pin; airport_pad_switch[5] = PadSwitchRegister(&switch_config);
    switch_config.GPIO_Pin = SW6_Pin; airport_pad_switch[6] = PadSwitchRegister(&switch_config);
    switch_config.GPIO_Pin = SW7_Pin; airport_pad_switch[7] = PadSwitchRegister(&switch_config);
}

static void AirportDroneInit()
{
    airport_drone[0] = (AirportDrone_t){.drone_id = 0, .pad_id = 0, .state = AIRPORT_DRONE_READY, .battery_pct = 100};
    airport_drone[1] = (AirportDrone_t){.drone_id = 1, .pad_id = 1, .state = AIRPORT_DRONE_READY, .battery_pct = 100};
    airport_drone[2] = (AirportDrone_t){.drone_id = 2, .pad_id = 2, .state = AIRPORT_DRONE_READY, .battery_pct = 100};
    airport_drone[3] = (AirportDrone_t){.drone_id = 3, .pad_id = 3, .state = AIRPORT_DRONE_READY, .battery_pct = 100};
}

static void AirportUpdateDroneStates()
{
    for (uint8_t pad = 0; pad < AIRPORT_DRONE_CNT; pad++)
        if (PadSwitchIsActive(airport_pad_switch[2 * pad]) && airport_drone[pad].state == AIRPORT_DRONE_FLYING)
            airport_drone[pad].state = AIRPORT_DRONE_CHARGING;
}

/* 设定某台电机目标角(发往电机 app) */
static void AirportMotorSetTarget(uint8_t index, float target_degree)
{
    if (index >= AIRPORT_MOTOR_CNT) return;
    airport_target_degree[index] = target_degree;
}

/* ---------------- 派单 ---------------- */
static void AirportCancelUnlaunched()
{
    for (uint8_t i = 0; i < AIRPORT_DRONE_CNT; i++)
        if (airport_drone[i].state == AIRPORT_DRONE_PUSHOUT)
        {
            airport_drone[i].state      = AIRPORT_DRONE_READY;
            airport_drone[i].mission_id = 0;
            // 收回: 目标设为当前实测角(由电机反馈), 原地停住
            AirportMotorSetTarget(airport_drone[i].pad_id, airport_motor_feed.angle_deg[airport_drone[i].pad_id]);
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
    mission->target_xyz_mm[0] = mission->target_xyz_mm[1] = mission->target_xyz_mm[2] = 0; // TODO 前哨坐标

    AirportMotorSetTarget(drone->pad_id, AIRPORT_PUSHOUT_DEG); // 推出到起飞位
    /* TODO: aircraft_comm 下发任务单; 起飞检测后置 FLYING */
}

static void AirportPlanMissions()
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

/* ---------------- 反馈 ---------------- */
static void AirportFillFeedback()
{
    for (uint8_t i = 0; i < AIRPORT_DRONE_CNT; i++)
    {
        airport_feedback_data.drone_state[i]   = (uint8_t)airport_drone[i].state;
        airport_feedback_data.drone_battery[i] = airport_drone[i].battery_pct;
    }
    for (uint8_t i = 0; i < AIRPORT_MOTOR_CNT; i++)
    {
        airport_feedback_data.motor_angle_deg[i]  = airport_motor_feed.angle_deg[i];
        airport_feedback_data.motor_target_deg[i] = airport_target_degree[i];
    }
    airport_feedback_data.wave = (uint8_t)plan.wave;
}

/* ---------------- 对外: Init + 核心任务 ---------------- */
void AirportCmdInit()
{
    // 1) 裁判感知 + 开关 + 飞机实例
    AirportDispatchInit();
    AirportPadSwitchInit();
    AirportDroneInit();
    airport_target_degree[0] = airport_target_degree[1] = airport_target_degree[2] = airport_target_degree[3] = 0.0f;

    // 2) 消息: 对外命令/反馈 + 对电机 app 的命令/反馈
    airport_sub            = SubRegister("airport_cmd", sizeof(Airport_Ctrl_Cmd_s));
    airport_pub            = PubRegister("airport_feed", sizeof(Airport_Upload_Data_s));
    airport_motor_cmd_pub  = PubRegister("airport_motor_cmd", sizeof(Airport_Motor_Cmd_s));
    airport_motor_feed_sub = SubRegister("airport_motor_feed", sizeof(Airport_Motor_Feed_s));
}

/* 机场调度核心任务 */
void AirportCmdTask()
{
    // 1) 取外部命令
    SubGetMessage(airport_sub, &airport_cmd_recv);

    // 2) 刷新感知 + 开关
    AirportDispatchUpdate(osKernelSysTick());
    PadSwitchScan();
    AirportUpdateDroneStates();

    // 3) 决策: 自动派单 / 停止
    if (airport_cmd_recv.work_mode == AIRPORT_MODE_STOP)
        AirportCancelUnlaunched();
    else
        AirportPlanMissions();

    // 4) 给电机 app 下发命令
    airport_motor_cmd.stop = (airport_cmd_recv.work_mode == AIRPORT_MODE_STOP) ? 1 : 0;
    for (uint8_t i = 0; i < AIRPORT_MOTOR_CNT; i++)
        airport_motor_cmd.target_deg[i] = airport_target_degree[i];
    PubPushMessage(airport_motor_cmd_pub, &airport_motor_cmd);

    // 5) 读电机反馈 -> 组装对外反馈
    SubGetMessage(airport_motor_feed_sub, &airport_motor_feed);
    AirportFillFeedback();
    PubPushMessage(airport_pub, &airport_feedback_data);
}
