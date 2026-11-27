#ifndef AIRPORT_DECISION_H
#define AIRPORT_DECISION_H

#include "airport_dispatch.h"

/* 初始化：启动机场调度感知(airport_dispatch)，在 robot.c RobotInit 中调用 */
void AirportDecisionInit(void);

/* 周期任务：刷新比赛运行态并执行调度决策，在 robot.c RobotTask 中调用 */
void AirportDecisionTask(void);

#endif