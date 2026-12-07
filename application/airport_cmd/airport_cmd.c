/**
 * @file airport_cmd.c
 * @brief 机场调度应用: 裁判分析 + 飞机通信 + 派单状态机 + 电机命令.
 *
 * 飞机通信流程(与 aircraft_comm 对接):
 *   DroneStatus -> 更新电池电压
 *   CHARGING 且电压 >= 阈值 -> 开始计时 -> 稳定固定时间 -> READY
 *   READY 且决策需要派单 -> 每 200ms 下发 MissionAssign, 直到 MissionAck
 *   收到 MissionAck -> 下发 PushOutCmd + 驱动齿条电机推出
 */
#include "airport_cmd.h"

#include "main.h"
#include "pad_switch.h"
#include "message_center.h"
#include "cmsis_os.h"
#include "aircraft_comm.h"
#include "remote_control.h"
#include "usart.h"

/* ---- 充电 / 派单参数 ---- */
#define AIRPORT_STROKE_DEG         360.0f   /* 推/拉一次 = 电机转一圈(齿条一个行程) */
#define AIRPORT_MOTOR_TIMEOUT_MS   6000u    /* 电机动作超时 */
#define AIRPORT_PUSHOUT_REPEAT_MS  200u     /* PushOutCmd 重发间隔 */
#define AIRPORT_READY_BATTERY_MV   12400u   /* 可派电压(3S 约 90%) */
#define AIRPORT_FULL_BATTERY_MV    12500u   /* 满电(可打 2 次) */
#define AIRPORT_CHARGE_SETTLE_MS   2000u    /* 达到电压后再稳定等待 */
#define AIRPORT_ASSIGN_REPEAT_MS   200u     /* 任务重发间隔 */
#define AIRPORT_ASSIGN_TIMEOUT_MS  2000u    /* 任务确认超时 */
#define AIRPORT_RESERVE_DRONES     1        /* 至少留 1 架守家 */

/* ---- 遥控调试参数 ---- */
#define AIRPORT_RC_MAX_DPS     180.0f   /* 摇杆满偏时的角度增量速度(度/秒) */
#define AIRPORT_RC_DEADBAND    30       /* 摇杆死区(raw, 满偏为 660) */

/* 遥控左拨杆 -> 控制模式 */
enum
{
    AIRPORT_CTRL_AUTO = 0,  /* 下: 自动派单(离线默认) */
    AIRPORT_CTRL_MANUAL,    /* 中: 遥控器直接控制 4 台电机 */
    AIRPORT_CTRL_SAFE,      /* 上: 无力保护(EN 断电) */
};

static AirportDrone_t     airport_drone[AIRPORT_DRONE_CNT];
static PadSwitchInstance *airport_pad_switch[PAD_SWITCH_CNT];
static float              airport_target_degree[AIRPORT_MOTOR_CNT];
static AircraftLinkInstance *aircraft_link[AIRPORT_DRONE_CNT];

static RC_ctrl_t *airport_rc;
static uint8_t    airport_control_mode = AIRPORT_CTRL_AUTO;
static uint32_t   airport_manual_last_ms;
static float      airport_manual_low[AIRPORT_MOTOR_CNT];  /* 遥控切入时的行程下限 */
static float      airport_manual_high[AIRPORT_MOTOR_CNT]; /* 遥控切入时的行程上限 */

static struct
{
    int8_t   target_pos;
    uint16_t target_h;
    uint8_t  next_sector;
    uint8_t  next_layer;
    uint8_t  next_slot;
    uint32_t wave;
} plan = {.target_pos = -1};

static Publisher_t          *airport_pub;
static Subscriber_t         *airport_sub;
static Airport_Ctrl_Cmd_s    airport_cmd_recv = {.work_mode = AIRPORT_MODE_AUTO};
static Airport_Upload_Data_s airport_feedback_data;

static Publisher_t          *airport_motor_cmd_pub;
static Subscriber_t         *airport_motor_feed_sub;
static Airport_Motor_Cmd_s   airport_motor_cmd;
static Airport_Motor_Feed_s  airport_motor_feed;

/* ---- 电机动作状态 / 落地开关 ---- */
typedef struct
{
    uint8_t  busy;
    uint8_t  is_push;
    uint8_t  pad;       /* 推出: 被推的象限; 拉回: 请求拉回的象限 */
    uint32_t start_ms;
} AirportMotorState_t;

static AirportMotorState_t motor_state[AIRPORT_MOTOR_CNT];
static uint8_t pad_landed_prev[AIRPORT_DRONE_CNT];
static uint8_t pad_pull_pending[AIRPORT_DRONE_CNT];

/* Q1/Q2 用 m0, Q3/Q4 用 m4; Q1/Q4 用 m1 拉回, Q2/Q3 用 m3 拉回 */
static uint8_t AirportPushMotor(uint8_t pad) { return (pad < 2u) ? 0u : 3u; }
static uint8_t AirportPullMotor(uint8_t pad) { return (pad == 0u || pad == 3u) ? 1u : 2u; }
static int8_t  AirportPushDir(uint8_t pad) { return (pad == 0u || pad == 3u) ? 1 : -1; }
static int8_t  AirportPullDir(uint8_t motor) { return (motor == 1u) ? -1 : 1; }

/* 拉回 pad 会同时影响的两象限中, 是否包含 other_pad */
static uint8_t AirportPullAffects(uint8_t pad, uint8_t other_pad)
{
    if (AirportPullMotor(pad) == 1u)
        return (other_pad == 0u || other_pad == 3u);
    return (other_pad == 1u || other_pad == 2u);
}

static void AirportMotorStart(uint8_t motor, int8_t dir, uint8_t is_push, uint8_t pad, uint32_t now_ms)
{
    airport_target_degree[motor] += (float)dir * AIRPORT_STROKE_DEG;
    motor_state[motor].busy = 1;
    motor_state[motor].is_push = is_push;
    motor_state[motor].pad = pad;
    motor_state[motor].start_ms = now_ms ? now_ms : 1;
}

static uint8_t AirportRequestPush(uint8_t pad, uint32_t now_ms)
{
    uint8_t motor = AirportPushMotor(pad);
    if (motor_state[motor].busy)
        return 0;
    AirportMotorStart(motor, AirportPushDir(pad), 1, pad, now_ms);
    return 1;
}

static void AirportRequestPull(uint8_t pad, uint32_t now_ms)
{
    uint8_t pull_motor = AirportPullMotor(pad);

    /* 推出电机正在动, 且它推出的象限落在本次拉回覆盖范围内 -> 等推出完成 */
    for (uint8_t m = 0; m < AIRPORT_MOTOR_CNT; m++)
    {
        if (motor_state[m].busy && motor_state[m].is_push &&
            AirportPullAffects(pad, motor_state[m].pad))
        {
            pad_pull_pending[pad] = 1;
            return;
        }
    }

    if (motor_state[pull_motor].busy)
    {
        pad_pull_pending[pad] = 1;
        return;
    }

    AirportMotorStart(pull_motor, AirportPullDir(pull_motor), 0, pad, now_ms);
    pad_pull_pending[pad] = 0;
}

static void AirportMotorTick(uint32_t now_ms)
{
    for (uint8_t m = 0; m < AIRPORT_MOTOR_CNT; m++)
    {
        if (!motor_state[m].busy)
            continue;
        uint32_t elapsed = (uint32_t)(now_ms - motor_state[m].start_ms);
        if (elapsed < 100u)
            continue; /* 给电机 app 一个周期接收新目标 */
        if (airport_motor_feed.at_target[m] || elapsed >= AIRPORT_MOTOR_TIMEOUT_MS)
            motor_state[m].busy = 0;
    }

    for (uint8_t pad = 0; pad < AIRPORT_DRONE_CNT; pad++)
        if (pad_pull_pending[pad])
            AirportRequestPull(pad, now_ms);
}

/* 落地开关上升沿 -> 拉回 */
static void AirportUpdateLandingSwitches(uint32_t now_ms)
{
    for (uint8_t pad = 0; pad < AIRPORT_DRONE_CNT; pad++)
    {
        uint8_t landed = PadSwitchIsActive(airport_pad_switch[2 * pad]);
        if (landed && !pad_landed_prev[pad])
            AirportRequestPull(pad, now_ms);
        pad_landed_prev[pad] = landed;
    }
}

/* ---------------- 遥控调试 ---------------- */

/* 左拨杆: 上=无力保护, 中=遥控, 下=自动; 离线默认自动 */
static uint8_t AirportReadControlMode(void)
{
    if (airport_rc == NULL || !RemoteControlIsOnline())
        return AIRPORT_CTRL_AUTO;

    uint8_t sw = airport_rc[TEMP].rc.switch_left;
    if (switch_is_up(sw))
        return AIRPORT_CTRL_SAFE;
    if (switch_is_mid(sw))
        return AIRPORT_CTRL_MANUAL;
    return AIRPORT_CTRL_AUTO;
}

/* 切出自动模式: 撤销未起飞任务、停止自动动作, 且不主动拉回 */
static void AirportDropMissions(void)
{
    for (uint8_t i = 0; i < AIRPORT_DRONE_CNT; i++)
    {
        AirportDrone_t *drone = &airport_drone[i];

        if (drone->state == AIRPORT_DRONE_PUSHOUT)
        {
            AircraftMessage_s push = {0};
            push.cmd_id = AIR_CMD_PUSH_OUT;
            push.drone_id = (uint8_t)(drone->drone_id + 1u);
            push.mission_id = drone->mission_id;
            push.will_push_out = 0;
            AircraftCommSend(aircraft_link[i], &push);
            drone->state = AIRPORT_DRONE_READY;
        }

        drone->mission_pending = 0;
        drone->mission_acked = 0;
        drone->assign_start_ms = 0;
        drone->last_assign_ms = 0;
        drone->mission_id = 0;
        drone->push_started = 0;
        drone->last_push_cmd_ms = 0;
    }

    for (uint8_t m = 0; m < AIRPORT_MOTOR_CNT; m++)
        motor_state[m].busy = 0;
    for (uint8_t pad = 0; pad < AIRPORT_DRONE_CNT; pad++)
        pad_pull_pending[pad] = 0;
}

static void AirportSetControlMode(uint8_t mode, uint32_t now_ms)
{
    if (mode == airport_control_mode)
        return;

    airport_control_mode = mode;
    AirportDropMissions();
    airport_manual_last_ms = now_ms;

    /* 目标对齐实测角度, 避免切换瞬间电机跳变 */
    if (mode != AIRPORT_CTRL_SAFE)
        for (uint8_t i = 0; i < AIRPORT_MOTOR_CNT; i++)
            airport_target_degree[i] = airport_motor_feed.angle_deg[i];

    /* 遥控行程限制以切入位置为基准, 前后各一个行程 */
    if (mode == AIRPORT_CTRL_MANUAL)
        for (uint8_t i = 0; i < AIRPORT_MOTOR_CNT; i++)
        {
            airport_manual_low[i]  = airport_target_degree[i] - AIRPORT_STROKE_DEG;
            airport_manual_high[i] = airport_target_degree[i] + AIRPORT_STROKE_DEG;
        }
}

/* 两个摇杆 4 通道各控制一台电机, 杆量积分成目标角 */
static void AirportManualDrive(uint32_t now_ms)
{
    uint32_t elapsed_ms = now_ms - airport_manual_last_ms;
    airport_manual_last_ms = now_ms;
    if (elapsed_ms > 50u)
        elapsed_ms = 50u; /* 任务卡顿时限幅, 防止单步过大 */
    float dt = (float)elapsed_ms * 0.001f;

    int16_t stick[AIRPORT_MOTOR_CNT] = {
        airport_rc[TEMP].rc.rocker_l1, /* 左竖直 -> m0(推出) */
        airport_rc[TEMP].rc.rocker_l_, /* 左水平 -> m1(拉回) */
        airport_rc[TEMP].rc.rocker_r_, /* 右水平 -> m2(拉回) */
        airport_rc[TEMP].rc.rocker_r1, /* 右竖直 -> m3(推出) */
    };

    for (uint8_t i = 0; i < AIRPORT_MOTOR_CNT; i++)
    {
        if (stick[i] <= AIRPORT_RC_DEADBAND && stick[i] >= -AIRPORT_RC_DEADBAND)
            continue;

        float delta = (float)stick[i] / (float)(RC_CH_VALUE_MAX - RC_CH_VALUE_OFFSET) *
                      AIRPORT_RC_MAX_DPS * dt;
        airport_target_degree[i] += delta;
        if (airport_target_degree[i] > airport_manual_high[i])
            airport_target_degree[i] = airport_manual_high[i];
        else if (airport_target_degree[i] < airport_manual_low[i])
            airport_target_degree[i] = airport_manual_low[i];
    }
}

/* ---------------- 工具 ---------------- */

static uint8_t AirportBatteryPctFromMv(uint16_t battery_mv)
{
    if (battery_mv <= 10000u) return 0;
    if (battery_mv >= 12600u) return 100;
    return (uint8_t)(((uint32_t)(battery_mv - 10000u) * 100u) / 2600u);
}

/* ---------------- 开关 / 飞机 ---------------- */

static void AirportPadSwitchInit(void)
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

static void AirportDroneInit(void)
{
    airport_drone[0] = (AirportDrone_t){.drone_id = 0, .pad_id = 0, .state = AIRPORT_DRONE_CHARGING};
    airport_drone[1] = (AirportDrone_t){.drone_id = 1, .pad_id = 1, .state = AIRPORT_DRONE_CHARGING};
    airport_drone[2] = (AirportDrone_t){.drone_id = 2, .pad_id = 2, .state = AIRPORT_DRONE_CHARGING};
    airport_drone[3] = (AirportDrone_t){.drone_id = 3, .pad_id = 3, .state = AIRPORT_DRONE_CHARGING};
}

/* 解析飞机的状态/结果/确认并更新决策侧状态 */
static void AirportPollAircraft(void)
{
    for (uint8_t i = 0; i < AIRPORT_DRONE_CNT; i++)
    {
        AircraftMessage_s message;
        AirportDrone_t *drone = &airport_drone[i];

        if (AircraftCommGetStatus(aircraft_link[i], &message))
        {
            drone->battery_mv = message.battery_mv;
            drone->battery_pct = AirportBatteryPctFromMv(message.battery_mv);
            if (drone->state == AIRPORT_DRONE_READY && drone->battery_mv < AIRPORT_READY_BATTERY_MV)
            {
                drone->state = AIRPORT_DRONE_CHARGING;
                drone->charge_reached_ms = 0;
            }
        }

        if (AircraftCommGetReport(aircraft_link[i], &message))
        {
            /* 架次结束: 回到充电态, 重新等待电压阈值 + 固定时间 */
            drone->state = AIRPORT_DRONE_CHARGING;
            drone->charge_reached_ms = 0;
            drone->mission_pending = 0;
            drone->mission_acked = 0;
            drone->assign_start_ms = 0;
        }

        if (AircraftCommGetMissionAck(aircraft_link[i], &message))
        {
            if (drone->mission_pending && message.mission_id == drone->mission_id)
                drone->mission_acked = 1;
        }
    }
}

/* 停机开关: 落位 -> 充电; 推出后离开停机位 -> 飞行 */
static void AirportUpdateDroneStates(void)
{
    for (uint8_t pad = 0; pad < AIRPORT_DRONE_CNT; pad++)
    {
        uint8_t docked = PadSwitchIsActive(airport_pad_switch[2 * pad]);
        if (docked && airport_drone[pad].state == AIRPORT_DRONE_FLYING)
            airport_drone[pad].state = AIRPORT_DRONE_CHARGING;
        if (!docked && airport_drone[pad].state == AIRPORT_DRONE_PUSHOUT)
            airport_drone[pad].state = AIRPORT_DRONE_FLYING;
    }
}

/* 充电: 电压达到阈值后稳定固定时间 -> READY */
static void AirportUpdateCharging(uint32_t now_ms)
{
    for (uint8_t i = 0; i < AIRPORT_DRONE_CNT; i++)
    {
        AirportDrone_t *drone = &airport_drone[i];
        if (drone->state != AIRPORT_DRONE_CHARGING)
            continue;

        if (drone->battery_mv < AIRPORT_READY_BATTERY_MV)
        {
            drone->charge_reached_ms = 0;
            continue;
        }

        if (drone->charge_reached_ms == 0)
        {
            drone->charge_reached_ms = now_ms ? now_ms : 1;
        }
        else if ((uint32_t)(now_ms - drone->charge_reached_ms) >= AIRPORT_CHARGE_SETTLE_MS)
        {
            drone->state = AIRPORT_DRONE_READY;
            drone->charge_reached_ms = 0;
        }
    }
}

/* ---------------- 派单 ---------------- */

static void AirportCancelUnlaunched(void)
{
    uint32_t now_ms = osKernelSysTick();

    for (uint8_t i = 0; i < AIRPORT_DRONE_CNT; i++)
    {
        AirportDrone_t *drone = &airport_drone[i];
        if (!drone->mission_pending && drone->state != AIRPORT_DRONE_PUSHOUT && !drone->push_started)
            continue;

        if (drone->state == AIRPORT_DRONE_PUSHOUT)
        {
            AircraftMessage_s push = {0};
            push.cmd_id = AIR_CMD_PUSH_OUT;
            push.drone_id = (uint8_t)(drone->drone_id + 1u);
            push.mission_id = drone->mission_id;
            push.will_push_out = 0;
            AircraftCommSend(aircraft_link[i], &push);

            if (drone->push_started)
                AirportRequestPull(drone->pad_id, now_ms);
        }

        drone->state = AIRPORT_DRONE_READY;
        drone->mission_id = 0;
        drone->mission_pending = 0;
        drone->mission_acked = 0;
        drone->assign_start_ms = 0;
        drone->last_assign_ms = 0;
        drone->push_started = 0;
        drone->last_push_cmd_ms = 0;
    }
}

static void AirportAssignDrone(AirportDrone_t *drone, uint8_t target_pos, uint8_t attempts)
{
    static uint16_t mission_seq = 0;
    mission_seq++;
    if (mission_seq == 0) mission_seq = 1;

    drone->sortie_id++;
    drone->mission_id = mission_seq;
    drone->mission_pending = 1;
    drone->mission_acked = 0;
    drone->assign_start_ms = 0;
    drone->last_assign_ms = 0;

    MissionAssign_t *mission = &drone->mission;
    mission->mission_id          = mission_seq;
    mission->sortie_id           = drone->sortie_id;
    mission->drone_id            = (uint8_t)(drone->drone_id + 1u);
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
    mission->target_xyz_mm[0] = mission->target_xyz_mm[1] = mission->target_xyz_mm[2] = 0; /* TODO 前哨坐标 */
}

/* 任务下发/重发/确认; 确认后启动推出电机并重发 PushOutCmd */
static void AirportDriveMissions(uint32_t now_ms)
{
    for (uint8_t i = 0; i < AIRPORT_DRONE_CNT; i++)
    {
        AirportDrone_t *drone = &airport_drone[i];

        if (drone->mission_pending)
        {
            if (drone->assign_start_ms == 0)
                drone->assign_start_ms = now_ms ? now_ms : 1;

            if (drone->mission_acked)
            {
                drone->mission_pending = 0;
                drone->mission_acked = 0;
                drone->assign_start_ms = 0;
                drone->last_assign_ms = 0;
                drone->state = AIRPORT_DRONE_PUSHOUT;
                drone->push_started = 0;
                drone->last_push_cmd_ms = 0;
                continue;
            }

            if (drone->last_assign_ms == 0 ||
                (uint32_t)(now_ms - drone->last_assign_ms) >= AIRPORT_ASSIGN_REPEAT_MS)
            {
                AircraftMessage_s assign = {0};
                assign.cmd_id = AIR_CMD_MISSION_ASSIGN;
                assign.drone_id = (uint8_t)(drone->drone_id + 1u);
                assign.mission_id = drone->mission_id;
                assign.target_pos = drone->mission.target_pos;
                assign.target_part = AIR_PART_MIDDLE;
                assign.hit_count = drone->mission.max_attempts;
                AircraftCommSend(aircraft_link[i], &assign);
                drone->last_assign_ms = now_ms ? now_ms : 1;
            }

            if ((uint32_t)(now_ms - drone->assign_start_ms) >= AIRPORT_ASSIGN_TIMEOUT_MS)
            {
                /* 飞机未确认: 取消本次派单, 回到 READY 等下一轮 */
                drone->mission_pending = 0;
                drone->mission_acked = 0;
                drone->assign_start_ms = 0;
                drone->last_assign_ms = 0;
                drone->state = AIRPORT_DRONE_READY;
            }
            continue;
        }

        if (drone->state == AIRPORT_DRONE_PUSHOUT)
        {
            if (!drone->push_started)
            {
                if (!AirportRequestPush(drone->pad_id, now_ms))
                    continue; /* 推出电机忙, 下一轮再试 */
                drone->push_started = 1;
            }

            if (motor_state[AirportPushMotor(drone->pad_id)].busy &&
                (drone->last_push_cmd_ms == 0 ||
                 (uint32_t)(now_ms - drone->last_push_cmd_ms) >= AIRPORT_PUSHOUT_REPEAT_MS))
            {
                AircraftMessage_s push = {0};
                push.cmd_id = AIR_CMD_PUSH_OUT;
                push.drone_id = (uint8_t)(drone->drone_id + 1u);
                push.mission_id = drone->mission_id;
                push.will_push_out = 1;
                AircraftCommSend(aircraft_link[i], &push);
                drone->last_push_cmd_ms = now_ms ? now_ms : 1;
            }
        }
    }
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
        if (airport_drone[i].state == AIRPORT_DRONE_READY &&
            !airport_drone[i].mission_pending &&
            airport_drone[i].battery_mv >= AIRPORT_READY_BATTERY_MV)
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
        uint8_t drone_attempts = (usable[j]->battery_mv >= AIRPORT_FULL_BATTERY_MV) ? attempts : 1;
        AirportAssignDrone(usable[j], (uint8_t)analysis->target_pos, drone_attempts);
    }
    if (count) plan.wave++;
}

/* ---------------- 反馈 ---------------- */

static void AirportFillFeedback(void)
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

void AirportCmdInit(void)
{
    AirportDispatchInit();
    AirportPadSwitchInit();
    AirportDroneInit();
    airport_target_degree[0] = airport_target_degree[1] = airport_target_degree[2] = airport_target_degree[3] = 0.0f;

    /* 4 路飞机通信: Drone1~4 = USART1/2/3/6 */
    aircraft_link[0] = AircraftCommRegister(&huart1, 1);
    aircraft_link[1] = AircraftCommRegister(&huart2, 2);
    aircraft_link[2] = AircraftCommRegister(&huart3, 3);
    aircraft_link[3] = AircraftCommRegister(&huart6, 4);

    /* DT7 调试遥控: UART5(剩余唯一空闲串口), 100k 8E2 DBUS */
    airport_rc = RemoteControlInit(&huart5);

    airport_sub            = SubRegister("airport_cmd", sizeof(Airport_Ctrl_Cmd_s));
    airport_pub            = PubRegister("airport_feed", sizeof(Airport_Upload_Data_s));
    airport_motor_cmd_pub  = PubRegister("airport_motor_cmd", sizeof(Airport_Motor_Cmd_s));
    airport_motor_feed_sub = SubRegister("airport_motor_feed", sizeof(Airport_Motor_Feed_s));
}

void AirportCmdTask(void)
{
    uint32_t now_ms = osKernelSysTick();

    SubGetMessage(airport_sub, &airport_cmd_recv);

    /* 0) 遥控模式判定(离线默认自动) + 模式切换处理 */
    uint8_t control_mode = AirportReadControlMode();
    AirportSetControlMode(control_mode, now_ms);

    /* 1) 飞机回包 -> 决策状态 */
    AirportPollAircraft();

    /* 2) 停机开关 + 飞机状态 */
    PadSwitchScan();
    AirportUpdateDroneStates();
    AirportUpdateCharging(now_ms);

    if (control_mode == AIRPORT_CTRL_AUTO)
    {
        /* 3) 裁判感知 + 落地拉回 + 电机动作 */
        AirportDispatchUpdate(now_ms);
        AirportUpdateLandingSwitches(now_ms);
        AirportMotorTick(now_ms);

        /* 4) 决策: 自动派单 / 停止 */
        if (airport_cmd_recv.work_mode == AIRPORT_MODE_STOP)
            AirportCancelUnlaunched();
        else
            AirportPlanMissions();

        /* 5) 任务下发/确认/推出 */
        AirportDriveMissions(now_ms);
    }
    else
    {
        /* 遥控/无力: 同步落地开关状态但不触发自动拉回 */
        for (uint8_t pad = 0; pad < AIRPORT_DRONE_CNT; pad++)
            pad_landed_prev[pad] = PadSwitchIsActive(airport_pad_switch[2 * pad]);

        if (control_mode == AIRPORT_CTRL_MANUAL && airport_rc != NULL)
            AirportManualDrive(now_ms);
        else
            airport_manual_last_ms = now_ms;
    }

    /* 6) 给电机 app 下发命令 */
    airport_motor_cmd.stop = (control_mode == AIRPORT_CTRL_SAFE) ||
                             (control_mode == AIRPORT_CTRL_AUTO &&
                              airport_cmd_recv.work_mode == AIRPORT_MODE_STOP);
    airport_motor_cmd.disable = (control_mode == AIRPORT_CTRL_SAFE) ? 1u : 0u;
    for (uint8_t i = 0; i < AIRPORT_MOTOR_CNT; i++)
        airport_motor_cmd.target_deg[i] = airport_target_degree[i];
    PubPushMessage(airport_motor_cmd_pub, &airport_motor_cmd);

    /* 7) 读电机反馈 -> 组装对外反馈 */
    SubGetMessage(airport_motor_feed_sub, &airport_motor_feed);
    AirportFillFeedback();
    PubPushMessage(airport_pub, &airport_feedback_data);
}
