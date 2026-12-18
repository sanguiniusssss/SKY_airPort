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
    uint8_t motor_fault_mask;
    uint8_t motion_blocked;
    uint8_t tx_fault_mask; /* 位0~3：对应飞机首帧提交超时 */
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

typedef enum
{
    DEPART_IDLE,
    DEPART_WAIT_PRESS,
    DEPART_WAIT_RELEASE,
    DEPART_RELEASED
} AirportDeparture_e;

/* 无人机实例 */
typedef struct
{
    uint8_t  drone_id;
    uint8_t  pad_id;
    volatile AirportDroneState_e state;
    uint8_t  battery_pct;
    uint16_t battery_mv;
    uint8_t  battery_valid;     /* 本次对接后是否收到过新电压(返航后需重新确认) */
    uint32_t last_rx_ms;        /* 最近一次收到飞机整包的时刻(0=未收到) */

    uint32_t charge_reached_ms; /* 首次达到可飞电压的时刻(0=未达到) */
    uint32_t launched_ms;       /* 推出完成且起降开关压下后释放 */
    AirportDeparture_e departure;
    uint8_t stroke_done;
    uint8_t tx_waiting;
    uint32_t tx_since_ms;
    uint8_t  last_result;       /* 飞机回传的上一任务结果(AircraftMissionResult_e) */
    uint8_t  result_cleared;    /* 下发新任务后已观察到飞机的 result=0 */
    uint8_t  push_started;      /* 推出电机已启动 */
    uint32_t last_push_cmd_ms;  /* 最近一次重发 任务/放行 的时刻 */

    uint16_t mission_id;
    uint16_t sortie_id;
    uint16_t reported_mission_id; /* 飞机最近一次回传的任务号(防重启后复号) */
    MissionAssign_t mission;
} AirportDrone_t;

void AirportCmdInit(void);
void AirportCmdTask(void);

#ifdef __cplusplus
}
#endif

#endif /* AIRPORT_CMD_H */
