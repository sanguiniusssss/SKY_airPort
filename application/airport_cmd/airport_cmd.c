/**
 * @file airport_cmd.c
 * @brief 机场调度应用: 裁判分析 + 飞机通信 + 派单状态机 + 电机命令.
 *
 * 飞机通信(与 aircraft_comm 对接, 仅在飞机停靠机库时通信):
 *   飞机周期性发送统一数据包: 电压实时刷新, mission_id/result 保持当前值
 *   CHARGING 且电压 >= 阈值 -> 开始计时 -> 稳定固定时间 -> READY
 *   READY 且决策需要派单 -> 下发整包任务 + 驱动齿条电机推出
 *   推出期间每 200ms 重发同一数据包; 不等飞机确认, 也不处理拒绝
 *   包内 mission_id 与本次任务匹配且 result=完成 -> 记录结果并回到 CHARGING
 */
#include "airport_cmd.h"

#include "main.h"
#include "pad_switch.h"
#include "message_center.h"
#include <math.h>
#include "aircraft_comm.h"
#include "remote_control.h"
#include "usart.h"

/* ---- 充电 / 派单参数 ---- */
#define AIRPORT_STROKE_DEG         360.0f   /* 推/拉一次 = 电机转一圈(齿条一个行程) */
#define AIRPORT_MOTOR_TIMEOUT_MS   6000u    /* 电机动作超时 */
#define AIRPORT_PUSHOUT_REPEAT_MS  200u     /* 任务/放行指令重发间隔 */
#define AIRPORT_READY_BATTERY_MV   12400u   /* 可派电压(3S 约 90%) */
#define AIRPORT_FULL_BATTERY_MV    12500u   /* 满电(可打 2 次) */
#define AIRPORT_CHARGE_SETTLE_MS   2000u    /* 达到电压后再稳定等待 */
#define AIRPORT_RESERVE_DRONES     1        /* 至少留 1 架守家 */
#define AIRPORT_LANDING_ALLOWANCE_S 10u     /* 飞行超时余量: 单架次时长外再加的降落/拉回时间 */
#define AIRPORT_DRONE_OFFLINE_MS   500u     /* 飞机在库通信超时: 超过无新包即判离线 */

/* ---- 遥控调试参数 ---- */
#define AIRPORT_RC_MAX_DPS     180.0f   /* 摇杆满偏时的角度增量速度(度/秒) */
#define AIRPORT_RC_DEADBAND    30       /* 摇杆死区(raw, 满偏为 660) */

/* 遥控左拨杆 -> 控制模式 */
enum
{
    AIRPORT_CTRL_AUTO = 0,  /* 下: 自动派单(离线默认) */
    AIRPORT_CTRL_MANUAL,    /* 中: 遥控器直接控制 4 台电机 */
    AIRPORT_CTRL_SAFE,      /* 上: 无力保护(EN 断电) */
    AIRPORT_CTRL_HOLD,      /* 停脉冲，保留锁轴 */
};

static AirportDrone_t     airport_drone[AIRPORT_DRONE_CNT];
static PadSwitchInstance *airport_pad_switch[PAD_SWITCH_CNT];
static float              airport_target_degree[AIRPORT_MOTOR_CNT];
static AircraftLinkInstance *aircraft_link[AIRPORT_DRONE_CNT];

static RC_ctrl_t *airport_rc;
static uint8_t    airport_control_mode = AIRPORT_CTRL_AUTO;
static uint8_t    airport_last_rc_mode = AIRPORT_CTRL_AUTO;
static int16_t    airport_stick[AIRPORT_MOTOR_CNT];
static uint32_t   airport_manual_last_ms;
static float      airport_home[AIRPORT_MOTOR_CNT]; /* 上电参考，不是绝对机械零点 */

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
    uint8_t  returning; /* 动作完成, 正在回 0 点 */
    uint8_t  fault;     /* 超时未到位: 锁定该电机, 不推进状态机 */
    uint8_t  pad;       /* 推出: 被推的象限; 拉回: 请求拉回的象限 */
    float    home_deg;  /* 动作前的位置(回 0 点的目标) */
    uint32_t start_ms;
} AirportMotorState_t;

static AirportMotorState_t motor_state[AIRPORT_MOTOR_CNT];
static uint8_t pad_landed_prev[AIRPORT_DRONE_CNT];
static uint8_t pad_pull_pending[AIRPORT_DRONE_CNT];
static uint8_t pad_pulling[AIRPORT_DRONE_CNT];        /* 拉回动作进行中(含等待干涉) */
static uint8_t pad_docked[AIRPORT_DRONE_CNT];         /* 已完成拉回, 在机库内: 才通信/充电 */
static uint8_t pad_ignore_landing[AIRPORT_DRONE_CNT]; /* 推出经过开关期间忽略"降落" */
static uint32_t pad_ignore_since_ms[AIRPORT_DRONE_CNT];

/* Q1/Q2 用 m0 推出, Q3/Q4 用 m3 推出; Q1/Q4 用 m1 拉回, Q2/Q3 用 m2 拉回 */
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
    uint32_t start_ms = now_ms ? now_ms : 1;

    motor_state[motor].home_deg = airport_home[motor];
    airport_target_degree[motor] = airport_home[motor] + (float)dir * AIRPORT_STROKE_DEG;
    motor_state[motor].busy = 1;
    motor_state[motor].is_push = is_push;
    motor_state[motor].returning = 0;
    motor_state[motor].pad = pad;
    motor_state[motor].start_ms = start_ms;

    if (is_push)
    {
        /* 推出途中飞机经过开关, 直到开关再次弹开都不算降落 */
        pad_ignore_landing[pad] = 1;
        pad_ignore_since_ms[pad] = start_ms;
    }
}

static uint8_t AirportCanPush(uint8_t pad)
{
    uint8_t motor = AirportPushMotor(pad);

    if (motor_state[motor].busy || motor_state[motor].fault)
        return 0;

    /* 拉回电机正在动, 且本次推出的象限被该拉回覆盖 -> 等拉回完成
     * (与拉回等待推出对称, 避免共享机构同时动作) */
    for (uint8_t m = 0; m < AIRPORT_MOTOR_CNT; m++)
    {
        if (motor_state[m].busy && !motor_state[m].is_push &&
            AirportPullAffects(motor_state[m].pad, pad))
            return 0;
    }

    return 1;
}

static void AirportRequestPull(uint8_t pad, uint32_t now_ms)
{
    uint8_t pull_motor = AirportPullMotor(pad);
    pad_pulling[pad] = 1;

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

    if (motor_state[pull_motor].busy || motor_state[pull_motor].fault)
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
        if (motor_state[m].fault)
            continue;
        uint32_t elapsed = (uint32_t)(now_ms - motor_state[m].start_ms);
        if (elapsed < 100u)
            continue; /* 给电机 app 一个周期接收新目标 */
        if (!airport_motor_feed.at_target[m])
        {
            if (elapsed < AIRPORT_MOTOR_TIMEOUT_MS)
                continue;
            /* fault_mask 独立禁止 STEP，不能仅靠位置误差归零停车。 */
            motor_state[m].fault = 1;
            airport_target_degree[m] = airport_motor_feed.angle_deg[m];
            return; /* 本轮不再推进其他轴或启动挂起动作 */
        }

        uint8_t pad = motor_state[m].pad;

        if (motor_state[m].returning)
        {
            /* 回 0 点完成 */
            motor_state[m].busy = 0;
            motor_state[m].returning = 0;
            continue;
        }

        /* 推/拉行程完成: 先更新飞机状态, 再命令电机回 0 点 */
        if (motor_state[m].is_push)
        {
            /* 飞机已被推出机库; 随后经过开关的触发不算降落 */
            airport_drone[pad].state = AIRPORT_DRONE_FLYING;
            airport_drone[pad].push_started = 0;
            airport_drone[pad].last_push_cmd_ms = 0;
            airport_drone[pad].launched_ms = now_ms ? now_ms : 1;
            airport_drone[pad].battery_valid = 0; /* 返航后需重新收到电压才能充电/ready */
            airport_drone[pad].last_rx_ms = 0;
            pad_docked[pad] = 0;
        }
        else
        {
            /* 拉回到位 -> 飞机入库, 此后才通信/充电(此时开关已弹开);
             * 要求本次对接收到新整包后才算电压有效 */
            pad_pulling[pad] = 0;
            pad_docked[pad] = 1;
            airport_drone[pad].battery_valid = 0;
            airport_drone[pad].last_rx_ms = 0;
        }

        airport_target_degree[m] = motor_state[m].home_deg; /* 返回 0 点 */
        motor_state[m].returning = 1;
        motor_state[m].start_ms = now_ms ? now_ms : 1;
    }

}

/* 每个停机位左右两个微动开关, 任一触发都视为经过(落地/推出) */
static uint8_t AirportPadLanded(uint8_t pad)
{
    return (uint8_t)(PadSwitchIsActive(airport_pad_switch[2u * pad]) ||
                     PadSwitchIsActive(airport_pad_switch[2u * pad + 1u]));
}

/* 微动开关是瞬时经过信号:
 *   降落触发(上升沿) -> 拉回; 拉回后开关弹开(下降沿), 飞机入库
 *   推出时飞机再次经过 -> 上升沿(忽略), 起飞后弹开 -> 下降沿, 恢复降落检测
 */
static void AirportUpdateLandingSwitches(uint32_t now_ms)
{
    for (uint8_t pad = 0; pad < AIRPORT_DRONE_CNT; pad++)
    {
        uint8_t landed = AirportPadLanded(pad);

        if (landed && !pad_landed_prev[pad])
        {
            if (pad_ignore_landing[pad])
            {
                /* 推出过程中经过开关, 不是降落 */
            }
            else if (!pad_docked[pad] && !pad_pulling[pad])
            {
                AirportRequestPull(pad, now_ms);
            }
        }
        else if (!landed && pad_landed_prev[pad])
        {
            /* 开关弹开: 拉回后入库, 或推出后飞机离开 */
            pad_ignore_landing[pad] = 0;
            /* 等待拉回期间开关已弹开(飞机可能滑走), 取消挂起的拉回 */
            if (pad_pull_pending[pad])
            {
                pad_pull_pending[pad] = 0;
                pad_pulling[pad] = 0;
            }
        }

        /* 推出后若开关始终未触发, 超时恢复降落检测;
         * 同时清 prev 使仍压在开关上的飞机会在下一周期补出上升沿 */
        if (pad_ignore_landing[pad] &&
            (uint32_t)(now_ms - pad_ignore_since_ms[pad]) > 10000u)
        {
            pad_ignore_landing[pad] = 0;
            pad_landed_prev[pad] = 0;
            continue;
        }

        pad_landed_prev[pad] = landed;
    }
    /* 先消费本周期的释放边沿，再重试共享轴上的等待请求。 */
    for (uint8_t pad = 0; pad < AIRPORT_DRONE_CNT; pad++)
        if (pad_pull_pending[pad])
            AirportRequestPull(pad, now_ms);
}

/* ---------------- 遥控调试 ---------------- */

static uint8_t AirportFaultMask(void)
{
    uint8_t mask = 0;
    for (uint8_t m = 0; m < AIRPORT_MOTOR_CNT; ++m)
        if (motor_state[m].fault)
            mask |= (uint8_t)(1u << m);
    return mask;
}

/* 手动失联不能继续积分旧杆量。无 DT7 的自动运行不受影响。 */
static uint8_t AirportReadControlMode(void)
{
    if (airport_rc == NULL || !RemoteControlIsOnline())
    {
        if (airport_last_rc_mode == AIRPORT_CTRL_MANUAL)
            airport_last_rc_mode = AIRPORT_CTRL_HOLD;
        return airport_last_rc_mode;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint8_t sw = airport_rc[TEMP].rc.switch_left;
    airport_stick[0] = airport_rc[TEMP].rc.rocker_l1;
    airport_stick[1] = airport_rc[TEMP].rc.rocker_l_;
    airport_stick[2] = airport_rc[TEMP].rc.rocker_r_;
    airport_stick[3] = airport_rc[TEMP].rc.rocker_r1;
    __set_PRIMASK(primask);

    uint8_t mode = AIRPORT_CTRL_HOLD;
    if (switch_is_up(sw))
        mode = AIRPORT_CTRL_SAFE;
    else if (switch_is_mid(sw))
    {
        mode = AIRPORT_CTRL_MANUAL;
        if (airport_control_mode != AIRPORT_CTRL_MANUAL)
            for (uint8_t i = 0; i < AIRPORT_MOTOR_CNT; ++i)
                if (airport_stick[i] > AIRPORT_RC_DEADBAND || airport_stick[i] < -AIRPORT_RC_DEADBAND)
                    mode = AIRPORT_CTRL_HOLD; /* 进入/重连手动前必须回中 */
    }
    else if (switch_is_down(sw))
        mode = AIRPORT_CTRL_AUTO;
    else if (airport_last_rc_mode == AIRPORT_CTRL_SAFE)
        mode = AIRPORT_CTRL_SAFE;

    airport_last_rc_mode = mode;
    return mode;
}

/* 切出自动模式: 撤销未起飞任务、停止自动动作, 且不主动拉回 */
static void AirportDropMissions(void)
{
    for (uint8_t i = 0; i < AIRPORT_DRONE_CNT; i++)
    {
        AirportDrone_t *drone = &airport_drone[i];

        if (drone->state != AIRPORT_DRONE_PUSHOUT)
            continue; /* 不撤销已经起飞的任务 */
        AircraftMessage_s clear = {0};
        clear.drone_id = (uint8_t)(drone->drone_id + 1u);
        AircraftCommSend(aircraft_link[i], &clear);
        drone->state = AIRPORT_DRONE_CHARGING;
        drone->battery_valid = 0;
        drone->charge_reached_ms = 0;
        if (drone->push_started)
            pad_docked[drone->pad_id] = 0;
        drone->launched_ms = 0;

        drone->mission_id = 0;
        drone->push_started = 0;
        drone->last_push_cmd_ms = 0;
    }

    for (uint8_t m = 0; m < AIRPORT_MOTOR_CNT; m++)
    {
        motor_state[m].busy = 0;
        motor_state[m].returning = 0;
    }
    for (uint8_t pad = 0; pad < AIRPORT_DRONE_CNT; pad++)
    {
        pad_pull_pending[pad] = 0;
        pad_pulling[pad] = 0;         /* 放弃进行中的拉回, 否则该 pad 永远不再响应落地 */
        pad_ignore_landing[pad] = 0;  /* 同步清掉"忽略降落"标记 */
    }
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

    /* 切回自动: 非自动期间 pad_landed_prev 被同步过, 清零后
     * 当前仍压在开关上的飞机会补一次上升沿, 正常触发拉回 */
    if (mode == AIRPORT_CTRL_AUTO)
        for (uint8_t pad = 0; pad < AIRPORT_DRONE_CNT; pad++)
            pad_landed_prev[pad] = 0;
}

/* 两个摇杆 4 通道各控制一台电机, 杆量积分成目标角 */
static void AirportManualDrive(uint32_t now_ms)
{
    uint32_t elapsed_ms = now_ms - airport_manual_last_ms;
    airport_manual_last_ms = now_ms;
    if (elapsed_ms > 50u)
        elapsed_ms = 50u; /* 任务卡顿时限幅, 防止单步过大 */
    float dt = (float)elapsed_ms * 0.001f;

    const int16_t *stick = airport_stick;

    for (uint8_t i = 0; i < AIRPORT_MOTOR_CNT; i++)
    {
        if (stick[i] <= AIRPORT_RC_DEADBAND && stick[i] >= -AIRPORT_RC_DEADBAND)
            continue;

        float delta = (float)stick[i] / (float)(RC_CH_VALUE_MAX - RC_CH_VALUE_OFFSET) *
                      AIRPORT_RC_MAX_DPS * dt;
        airport_target_degree[i] += delta;
        if (airport_target_degree[i] > airport_home[i] + AIRPORT_STROKE_DEG)
            airport_target_degree[i] = airport_home[i] + AIRPORT_STROKE_DEG;
        else if (airport_target_degree[i] < airport_home[i] - AIRPORT_STROKE_DEG)
            airport_target_degree[i] = airport_home[i] - AIRPORT_STROKE_DEG;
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

/* 飞机在库通信是否在线: 超过阈值没收到新整包即离线 */
static uint8_t AirportDroneOnline(const AirportDrone_t *drone, uint32_t now_ms)
{
    return (drone->last_rx_ms != 0 &&
            (uint32_t)(now_ms - drone->last_rx_ms) <= AIRPORT_DRONE_OFFLINE_MS) ? 1u : 0u;
}

/* 解析飞机整包数据; 飞机只在库内通信, 收到帧即说明已完成拉回 */
static void AirportPollAircraft(uint32_t now_ms)
{
    for (uint8_t i = 0; i < AIRPORT_DRONE_CNT; i++)
    {
        AircraftMessage_s message;
        AirportDrone_t *drone = &airport_drone[i];

        if (!AircraftCommGetMessage(aircraft_link[i], &message))
            continue;

        /* 记录飞机当前存的任务号: 派单时避开它, 防止机场重启后复号导致飞机不认新任务 */
        drone->reported_mission_id = message.mission_id;

        /* 收到整包 = 飞机正在库内通信(上电时已在库的飞机也由此确认入库) */
        if (drone->state == AIRPORT_DRONE_CHARGING || drone->state == AIRPORT_DRONE_READY)
            pad_docked[drone->pad_id] = 1;

        if (!pad_docked[drone->pad_id])
            continue;

        drone->last_rx_ms = now_ms ? now_ms : 1;
        drone->battery_valid = 1;
        drone->battery_mv = message.battery_mv;
        drone->battery_pct = AirportBatteryPctFromMv(message.battery_mv);
        if (drone->state == AIRPORT_DRONE_READY && drone->battery_mv < AIRPORT_READY_BATTERY_MV)
        {
            drone->state = AIRPORT_DRONE_CHARGING;
            drone->charge_reached_ms = 0;
        }

        /* 任务完成: 同一 mission_id 且飞机在库(非推出中)即结算;
         * 不要求先看到 result=0, 否则返航首包已是 1 时结果永远无法结算.
         * mission_id 每次派单唯一且避开飞机回传过的旧号, 不会误判 */
        if (drone->mission_id != 0 && message.mission_id == drone->mission_id)
        {
            if (message.result == AIR_RESULT_UNFINISHED)
                drone->result_cleared = 1;

            if (message.result == AIR_RESULT_DONE &&
                drone->state != AIRPORT_DRONE_PUSHOUT)
            {
                drone->last_result = message.result;
                drone->mission_id = 0; /* 本次已结算, 防止同一结果反复触发 */
                drone->result_cleared = 0;
                drone->state = AIRPORT_DRONE_CHARGING;
                drone->charge_reached_ms = 0;
                drone->push_started = 0;
                drone->last_push_cmd_ms = 0;
            }
        }
    }
}

/* 拉回到位(入库) -> 充电; 推出行程完成时已在 MotorTick 中置 FLYING.
 * 超时判失联(LOST)的飞机如果后来返回入库, 同样恢复为充电. */
static void AirportUpdateDroneStates(void)
{
    for (uint8_t pad = 0; pad < AIRPORT_DRONE_CNT; pad++)
    {
        AirportDrone_t *drone = &airport_drone[pad];
        if (!pad_docked[pad])
            continue;
        if (drone->state == AIRPORT_DRONE_FLYING || drone->state == AIRPORT_DRONE_LOST)
        {
            drone->state = AIRPORT_DRONE_CHARGING;
            drone->launched_ms = 0;
        }
    }
}

/* 飞行超时: 起飞后超过 单架次时长+降落余量 仍未归库 -> 判失联, 释放波次.
 * 失联飞机若之后返回, 由 AirportUpdateDroneStates 恢复为充电. */
static void AirportUpdateFlightTimeout(uint32_t now_ms)
{
    uint32_t timeout_ms =
        ((uint32_t)AirportDispatchGetConfig()->sortie_max_s +
         AIRPORT_LANDING_ALLOWANCE_S) * 1000u;

    for (uint8_t i = 0; i < AIRPORT_DRONE_CNT; i++)
    {
        AirportDrone_t *drone = &airport_drone[i];
        if (drone->state != AIRPORT_DRONE_FLYING || drone->launched_ms == 0)
            continue;
        if ((uint32_t)(now_ms - drone->launched_ms) < timeout_ms)
            continue;

        drone->state = AIRPORT_DRONE_LOST;
        drone->mission_id = 0;
        drone->result_cleared = 0;
        drone->launched_ms = 0;
        drone->push_started = 0;
        drone->last_push_cmd_ms = 0;
    }
}

/* 本波次是否还有飞机在外(推出中/飞行中): 有则不派下一波 */
static uint8_t AirportWaveOut(void)
{
    for (uint8_t i = 0; i < AIRPORT_DRONE_CNT; i++)
        if (airport_drone[i].state == AIRPORT_DRONE_PUSHOUT ||
            airport_drone[i].state == AIRPORT_DRONE_FLYING)
            return 1;
    return 0;
}

/* 充电: 电压达到阈值后稳定固定时间 -> READY */
static void AirportUpdateCharging(uint32_t now_ms)
{
    for (uint8_t i = 0; i < AIRPORT_DRONE_CNT; i++)
    {
        AirportDrone_t *drone = &airport_drone[i];

        if (drone->state == AIRPORT_DRONE_READY)
        {
            /* READY 需持续有在库新电压证据; 断联/电压不足/无有效读数即回充电 */
            if (!pad_docked[drone->pad_id] || !drone->battery_valid ||
                !AirportDroneOnline(drone, now_ms) ||
                drone->battery_mv < AIRPORT_READY_BATTERY_MV)
            {
                drone->state = AIRPORT_DRONE_CHARGING;
                drone->charge_reached_ms = 0;
            }
            continue;
        }

        if (drone->state != AIRPORT_DRONE_CHARGING)
            continue;

        /* 只有拉回入库、在线且本次已经收到新电压时才结算充电;
         * 稳定期必须持续有新包, 旧缓存值不能让飞机通过 */
        if (!pad_docked[drone->pad_id] || !drone->battery_valid ||
            !AirportDroneOnline(drone, now_ms) ||
            drone->battery_mv < AIRPORT_READY_BATTERY_MV)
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


static void AirportAssignDrone(AirportDrone_t *drone, uint8_t target_pos, uint8_t attempts)
{
    static uint16_t mission_seq = 0;
    /* 跳过 0 和该机上次回传的任务号: 机场单独重启后计数从 1 开始,
     * 若与飞机内存里的任务号相同, 飞机会当成旧任务而不清 result, 永远等不到 0→1 */
    do
    {
        mission_seq++;
    } while (mission_seq == 0 || mission_seq == drone->reported_mission_id);

    drone->sortie_id++;
    drone->mission_id = mission_seq;
    drone->result_cleared = 0;
    drone->state = AIRPORT_DRONE_PUSHOUT; /* 直接进入推出, 不等飞机确认 */
    drone->push_started = 0;
    drone->last_push_cmd_ms = 0;
    drone->launched_ms = 0;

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

/* 推出: 启动电机, 期间重发整包任务(不等飞机确认).
 * 启动推出前复核比赛状态/目标有效性, 避免等待共享电机期间比赛结束或失效的任务继续推出 */
static void AirportDriveMissions(uint32_t now_ms)
{
    const AirportAnalysis_t *analysis = AirportDispatchGetAnalysis();

    for (uint8_t i = 0; i < AIRPORT_DRONE_CNT; i++)
    {
        AirportDrone_t *drone = &airport_drone[i];

        if (drone->state != AIRPORT_DRONE_PUSHOUT)
            continue;

        if (!drone->push_started)
        {
            /* 等待共享电机时可能失去触点；只在真正开始推出前检查。 */
            uint16_t required_mv = drone->mission.max_attempts > 1u ?
                                   AIRPORT_FULL_BATTERY_MV : AIRPORT_READY_BATTERY_MV;
            uint8_t ready = pad_docked[drone->pad_id] && drone->battery_valid &&
                            AirportDroneOnline(drone, now_ms) && drone->battery_mv >= required_mv;
            if (!ready || analysis == NULL || !analysis->has_target || !analysis->can_attack_now ||
                (uint8_t)analysis->target_pos != drone->mission.target_pos)
            {
                /* 尚未推出: 撤销任务, 不发推出 */
                AircraftMessage_s clear = {0};
                clear.drone_id = (uint8_t)(drone->drone_id + 1u);
                AircraftCommSend(aircraft_link[i], &clear);
                drone->state = ready ? AIRPORT_DRONE_READY : AIRPORT_DRONE_CHARGING;
                drone->charge_reached_ms = 0;
                drone->mission_id = 0;
                drone->push_started = 0;
                drone->last_push_cmd_ms = 0;
                continue;
            }
            if (!AirportCanPush(drone->pad_id))
                continue; /* 推出电机忙, 下一轮再试 */
        }

        uint8_t motor = AirportPushMotor(drone->pad_id);
        if (!drone->push_started ||
            (motor_state[motor].busy && !motor_state[motor].fault &&
             (uint32_t)(now_ms - drone->last_push_cmd_ms) >= AIRPORT_PUSHOUT_REPEAT_MS))
        {
            AircraftMessage_s assign = {0};
            assign.drone_id = (uint8_t)(drone->drone_id + 1u);
            assign.mission_id = drone->mission_id;
            assign.target_pos = drone->mission.target_pos;
            assign.target_part = AIR_PART_MIDDLE;
            assign.hit_count = drone->mission.max_attempts;
            /* 只要求本地 DMA 接受首帧，不增加飞机端 ACK。 */
            if (AircraftCommSend(aircraft_link[i], &assign) != 0)
                continue;
            drone->last_push_cmd_ms = now_ms;
            if (!drone->push_started)
            {
                AirportMotorStart(motor, AirportPushDir(drone->pad_id), 1, drone->pad_id, now_ms);
                drone->push_started = 1;
            }
        }
    }
}

static void AirportPlanMissions(uint32_t now_ms)
{
    const AirportAnalysis_t *analysis = AirportDispatchGetAnalysis();
    const AirportRun_t      *run      = AirportDispatchGetRun();
    const AirportConfig_t   *config   = AirportDispatchGetConfig();

    /* 批次制: 本批全部归库(或超时失联)之前不派下一批, 期间也不撤销任务;
     * 下一批直接用最新的裁判/前哨状态重新决策, 这样避免中途撤销 */
    if (AirportWaveOut())
        return;

    if (analysis == NULL || !analysis->has_target || !analysis->can_attack_now)
    {
        plan.target_pos = -1;
        plan.target_h   = 0;
        return;
    }

    /* 此刻没有在外飞机: 目标/命中数变化只更新下一批的计划, 无需撤销 */
    plan.target_pos = (int8_t)analysis->target_pos;
    plan.target_h   = analysis->hits_remaining;

    AirportDrone_t *usable[AIRPORT_DRONE_CNT];
    uint8_t usable_num = 0;
    for (uint8_t i = 0; i < AIRPORT_DRONE_CNT; i++)
        if (airport_drone[i].state == AIRPORT_DRONE_READY &&
            pad_docked[airport_drone[i].pad_id] &&
            airport_drone[i].battery_valid &&
            AirportDroneOnline(&airport_drone[i], now_ms) &&
            airport_drone[i].battery_mv >= AIRPORT_READY_BATTERY_MV)
            usable[usable_num++] = &airport_drone[i];
    if (usable_num <= AIRPORT_RESERVE_DRONES) return;
    uint8_t dispatchable = usable_num - AIRPORT_RESERVE_DRONES;

    /* 高电量优先(减少共享电机冲突/保证次数) */
    for (uint8_t a = 0; a < usable_num; a++)
        for (uint8_t b = (uint8_t)(a + 1u); b < usable_num; b++)
            if (usable[b]->battery_mv > usable[a]->battery_mv)
            {
                AirportDrone_t *tmp = usable[a];
                usable[a] = usable[b];
                usable[b] = tmp;
            }

    /* 按总需求 H 贪心分配每架命中次数(1~2): 电量不足满电只能 1 次,
     * 保证总次数覆盖 H, 不再出现“按2次算机数、再降成1次导致少派” */
    uint16_t h = analysis->hits_remaining;
    uint8_t ample = (run->stage_remain_time > (2 * config->sortie_max_s + config->return_margin_s)) ? 1u : 0u;
    uint16_t remaining = h;
    uint8_t dispatched = 0;

    for (uint8_t j = 0; j < dispatchable && remaining > 0; j++)
    {
        uint8_t cap = (usable[j]->battery_mv >= AIRPORT_FULL_BATTERY_MV) ? 2u : 1u;
        if (h == 2u && !ample) cap = 1u; /* 时间紧张时两架并行各1次 */
        uint8_t give = (remaining < cap) ? (uint8_t)remaining : cap;
        AirportAssignDrone(usable[j], (uint8_t)analysis->target_pos, give);
        remaining = (uint16_t)(remaining - give);
        dispatched++;
    }
    if (dispatched) plan.wave++;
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
    airport_feedback_data.motor_fault_mask = airport_motor_cmd.fault_mask;
    airport_feedback_data.motion_blocked = airport_motor_cmd.stop;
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
    uint32_t now_ms = HAL_GetTick();
    static uint8_t airport_targets_aligned = 0;

    /* 同一任务中先取上一周期反馈，不能用未收到的全零值初始化。 */
    if (!SubGetMessage(airport_motor_feed_sub, &airport_motor_feed))
    {
        airport_motor_cmd.stop = 1;
        if (!airport_targets_aligned)
            airport_motor_cmd.disable = 1;
        PubPushMessage(airport_motor_cmd_pub, &airport_motor_cmd);
        return;
    }
    if (!airport_targets_aligned)
    {
        for (uint8_t i = 0; i < AIRPORT_MOTOR_CNT; i++)
            airport_home[i] = airport_target_degree[i] = airport_motor_feed.angle_deg[i];
        airport_targets_aligned = 1;
    }

    SubGetMessage(airport_sub, &airport_cmd_recv);

    /* 0) 遥控模式判定(离线默认自动) + 模式切换处理 */
    uint8_t control_mode = AirportReadControlMode();
    if (control_mode != AIRPORT_CTRL_SAFE &&
        (airport_cmd_recv.work_mode == AIRPORT_MODE_STOP || AirportFaultMask()))
        control_mode = AIRPORT_CTRL_HOLD;
    if (control_mode == AIRPORT_CTRL_AUTO && airport_control_mode != AIRPORT_CTRL_AUTO)
    {
        /* 中途停止或调试后，不从未知行程直接开始自动推拉。 */
        for (uint8_t m = 0; m < AIRPORT_MOTOR_CNT; m++)
            if (fabsf(airport_motor_feed.angle_deg[m] - airport_home[m]) > AIRPORT_POS_TOL_DEG)
                control_mode = AIRPORT_CTRL_HOLD;
    }
    AirportSetControlMode(control_mode, now_ms);

    /* 1) 停机开关: 只检测“落地/离开”事件并触发拉回/推出时序;
     *    飞机刚接触开关时还没入库, 此时不通信, 通信与充电由拉回到位(pad_docked)决定 */
    PadSwitchScan();

    /* 2) 停靠飞机回包: 只有拉回到位后才会收到整包, 据此更新电池/结算任务 */
    AirportPollAircraft(now_ms);
    AirportUpdateDroneStates();
    AirportUpdateCharging(now_ms);

    if (control_mode == AIRPORT_CTRL_AUTO)
    {
        /* 3) 裁判感知 + 落地拉回 + 电机动作 */
        AirportDispatchUpdate(HAL_GetTick()); /* 与裁判 ISR 使用同一时基 */
        AirportMotorTick(now_ms);
        AirportUpdateFlightTimeout(now_ms);

        if (AirportFaultMask())
        {
            control_mode = AIRPORT_CTRL_HOLD;
            AirportSetControlMode(control_mode, now_ms);
        }
        else
        {
            AirportUpdateLandingSwitches(now_ms);
            AirportPlanMissions(now_ms);
            AirportDriveMissions(now_ms);
        }
    }
    else
    {
        /* 遥控/无力: 同步落地开关状态但不触发自动拉回 */
        for (uint8_t pad = 0; pad < AIRPORT_DRONE_CNT; pad++)
            pad_landed_prev[pad] = AirportPadLanded(pad);

        if (control_mode == AIRPORT_CTRL_MANUAL && airport_rc != NULL)
            AirportManualDrive(now_ms);
        else
            airport_manual_last_ms = now_ms;
    }

    /* 6) 给电机 app 下发命令 */
    airport_motor_cmd.stop = control_mode == AIRPORT_CTRL_SAFE || control_mode == AIRPORT_CTRL_HOLD;
    airport_motor_cmd.fault_mask = AirportFaultMask();
    airport_motor_cmd.disable = (control_mode == AIRPORT_CTRL_SAFE) ? 1u : 0u;
    for (uint8_t i = 0; i < AIRPORT_MOTOR_CNT; i++)
        airport_motor_cmd.target_deg[i] = airport_target_degree[i];
    PubPushMessage(airport_motor_cmd_pub, &airport_motor_cmd);

    /* 7) 组装对外反馈 */
    AirportFillFeedback();
    PubPushMessage(airport_pub, &airport_feedback_data);
}
