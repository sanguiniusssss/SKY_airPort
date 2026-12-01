/**
 * @file airport_decision.h
 * @brief 机场调度决策应用: 裁判分析 -> 选目标/派单/飞机状态机 -> 驱动电机与飞机.
 *
 * 类型对齐 2027_field 交接文档(tools/airport.py): MissionAssign / DroneInstance。
 */
#ifndef AIRPORT_DECISION_H
#define AIRPORT_DECISION_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stdint.h"
#include "airport_dispatch.h"

/* 无人机状态复用 airport_dispatch.h 的 AirportDroneState_e:
 * CHARGING/READY/PUSHOUT/FLYING/HAULBACK/LOST. */

/* 任务单(对应决策规范 6.4) */
typedef struct
{
    uint32_t mission_id;
    uint32_t sortie_id;
    uint8_t  drone_id;
    uint8_t  target_pos;        // 0=R / 1=B
    uint8_t  max_attempts;      // 1 或 2
    uint8_t  approach_sector;   // 进近方位 0-3
    uint8_t  altitude_layer;    // 高度层 0-3
    uint8_t  launch_slot;       // 起飞时隙
    uint8_t  return_deadline_s; // 最晚返航(s)
    uint8_t  min_battery_pct;   // 返航最低电量
    uint16_t abort_mask;        // 中止掩码(预留)
    uint8_t  post_destroy_action;
    uint8_t  landing_pad;
    int32_t  target_xyz_mm[3];  // 目标坐标(毫米)
} MissionAssign_t;

/* 无人机实例(带任务单; 命名避开 airport_dispatch 的 AirportDroneInstance_t) */
typedef struct
{
    uint8_t  drone_id;
    uint8_t  pad_id;
    volatile AirportDroneState_e state;
    uint8_t  battery_pct;
    uint32_t mission_id;
    uint32_t sortie_id;
    MissionAssign_t mission;
} AirportDrone_t;

/** @brief 初始化: 裁判感知 + 电机子系统 + 8 路开关 + 4 架飞机实例 */
void AirportDecisionInit(void);

/** @brief 周期任务: 刷新裁判 + 扫开关 + 电机位置环 + 派单调度 */
void AirportDecisionTask(void);

#ifdef __cplusplus
}
#endif

#endif /* AIRPORT_DECISION_H */
