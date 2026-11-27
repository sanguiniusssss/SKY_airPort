#include "airport_decision.h"
#include "main.h"

/* 初始化：启动裁判系统感知(airport_dispatch) */
void AirportDecisionInit(void)
{
    AirportDispatchInit();
}

/* 周期任务：刷新比赛运行态，并基于 airport_run / airport_config 做调度决策 */
void AirportDecisionTask(void)
{
    AirportDispatchUpdate(HAL_GetTick());

    /* TODO: 机场调度决策——读取 airport_run 与 airport_config
     * 1. 归属判定: 用 airport_run.outpost_R/outpost_B_HP + AirportConfig.color 定敌方前哨
     * 2. 环境判定: stage_remain_time 结合 config 的出击时限/返航余量
     * 3. 电量/增益: electricity_current + attack_buff / damage_base 测算撞击次数
     * 4. 输出: 状态机推进 quadrotorInstance_t(充电/准备/推出/飞行/收回)
     */
}