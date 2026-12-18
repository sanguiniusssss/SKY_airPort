/**
 * @file airport_decision.h
 * @brief 机场**电机控制**应用(只做电机, chassis.c 形式): 4 台步进电机位置闭环.
 *
 * 解耦: 本 app 只负责电机。调度/裁判/开关/飞机状态在 airport_cmd app,
 *       两者通过 message_center 通信:
 *         订阅 "airport_motor_cmd" (Airport_Motor_Cmd_s 目标角)
 *         发布 "airport_motor_feed"(Airport_Motor_Feed_s 角度/到位)
 */
#ifndef AIRPORT_DECISION_H
#define AIRPORT_DECISION_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stdint.h"

#define AIRPORT_MOTOR_CNT 4
#define AIRPORT_POS_TOL_DEG 0.5f

/* 电机命令(调度 app -> 本 app) */
typedef struct
{
    uint8_t stop;                          // 1: 停止 STEP 输出(仍锁轴)
    uint8_t disable;                       // 1: 无力保护(EN 断电, 无保持力矩)
    uint8_t fault_mask;                    // bit i: 停止该轴 STEP，保持锁轴
    float   target_deg[AIRPORT_MOTOR_CNT]; // 各电机目标角(度)
} Airport_Motor_Cmd_s;

/* 电机反馈(本 app -> 调度 app) */
typedef struct
{
    float   angle_deg[AIRPORT_MOTOR_CNT];  // 各电机实测角(度)
    uint8_t at_target[AIRPORT_MOTOR_CNT];  // 各电机是否到位
} Airport_Motor_Feed_s;

void AirportDecisionInit(void);
void AirportDecisionTask(void);

#ifdef __cplusplus
}
#endif

#endif /* AIRPORT_DECISION_H */
