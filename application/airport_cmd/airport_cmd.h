/**
 * @file airport_cmd.h
 * @brief 机场**调度**应用(与电机解耦): 裁判分析 -> 选目标/派单/飞机状态机/开关.
 *        通过 message_center 给电机 app(airport_decision)下发目标角("airport_motor_cmd"),
 *        并读取电机反馈("airport_motor_feed"). 对外: 命令 "airport_cmd" / 反馈 "airport_feed".
 */
#ifndef AIRPORT_CMD_H
#define AIRPORT_CMD_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stdint.h"
#include "airport_dispatch.h"   /* AirportDroneState_e / Analysis / Run / Config */
#include "airport_decision.h"   /* Airport_Motor_Cmd_s / AIRPORT_MOTOR_CNT */

#define AIRPORT_DRONE_CNT 4

/* 外部工作模式 */
typedef enum
{
    AIRPORT_MODE_AUTO = 0, // 自动派单
    AIRPORT_MODE_STOP = 1, // 停止
} AirportWorkMode_e;

typedef struct
{
    uint8_t work_mode; // AirportWorkMode_e
} Airport_Ctrl_Cmd_s;

/* 对外状态反馈 */
typedef struct
{
    uint8_t drone_state[AIRPORT_DRONE_CNT];
    uint8_t drone_battery[AIRPORT_DRONE_CNT];
    float   motor_angle_deg[AIRPORT_MOTOR_CNT];
    float   motor_target_deg[AIRPORT_MOTOR_CNT];
    uint8_t wave;
} Airport_Upload_Data_s;

/* 任务单(对应决策规范 6.4) */
typedef struct
{
    uint16_t mission_id;
    uint16_t sortie_id;
    uint8_t  drone_id;
    uint8_t  target_pos;
    uint8_t  max_attempts;
    uint8_t  approach_sector;
    uint8_t  altitude_layer;
    uint8_t  launch_slot;
    uint8_t  return_deadline_s;
    uint8_t  min_battery_pct;
    uint16_t abort_mask;
    uint8_t  post_destroy_action;
    uint8_t  landing_pad;
    int32_t  target_xyz_mm[3];
} MissionAssign_t;

/* 无人机实例 */
typedef struct
{
    uint8_t  drone_id;
    uint8_t  pad_id;
    volatile AirportDroneState_e state;
    uint8_t  battery_pct;
    uint16_t battery_mv;

    uint32_t charge_reached_ms; /* 首次达到可飞电压的时刻(0=未达到) */
    uint8_t  mission_pending;   /* 已派单, 等待 MissionAck */
    uint8_t  mission_acked;     /* 飞机已确认收到任务 */
    uint32_t assign_start_ms;   /* 首次下发任务的时刻(用于超时) */
    uint32_t last_assign_ms;    /* 最近一次重发任务的时刻 */
    uint8_t  push_started;      /* 推出电机已启动 */
    uint32_t last_push_cmd_ms;  /* 最近一次重发 PushOutCmd 的时刻 */

    uint16_t mission_id;
    uint16_t sortie_id;
    MissionAssign_t mission;
} AirportDrone_t;

void AirportCmdInit(void);
void AirportCmdTask(void);

#ifdef __cplusplus
}
#endif

#endif /* AIRPORT_CMD_H */
