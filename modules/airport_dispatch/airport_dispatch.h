/**
 * @file airport_dispatch.h
 * @brief 机场决策数据缓存与接口。
 *
 * 职责边界：
 *   - 本模块只做“裁判数据 → 分析结果”的转换；
 *   - 不负责派单、串口、无人机选择（这些在 app 层）；
 *   - 不依赖 HAL/RTOS 时间，`now_ms` 由 app 注入。
 *
 * 命名约定：
 *   - 枚举类型：AirportXxx_e，枚举值 AIRPORT_XXX_YYY；
 *   - 结构体：AirportXxx_t；
 *   - 模块静态变量：s_ 前缀；
 *   - 内部函数：AirportXxx()。
 *
 * 前哨“控制”与“归属”是两件事：
 *   - control：0x0101 的己方视角状态（0 完全 / 1 临时 / 2 未控制），
 *     随增益点连续激活或击毁前哨站动态变化（2027 规则 表 5-21）；
 *   - owner：前哨站本身属于哪一方，只在“阵地由一方完全控制、经击毁前哨站
 *     转为另一方完全控制”时随重建变化——重建为另一方拥有的前哨站（500 HP，
 *     见规则 5.6.1）；临时控制不改变归属；
 *   - 敌方前哨站可能出现在任一方的阵地上，目标选择按归属而不是场地侧。
 */
#ifndef AIRPORT_DISPATCH_H
#define AIRPORT_DISPATCH_H

#include <stdint.h>
#include <stdbool.h>
#include "rm_referee.h"

/* 我方颜色 */
typedef enum
{
    AIRPORT_COLOR_RED = 0,
    AIRPORT_COLOR_BLUE = 1,
} AirportColor_e;

/* 前哨归属（不是控制状态） */
typedef enum
{
    AIRPORT_OWNER_OWN = 0,     // 归属我方
    AIRPORT_OWNER_ENEMY = 1,   // 归属敌方
    AIRPORT_OWNER_NONE = 2,    // 已被击毁
    AIRPORT_OWNER_UNKNOWN = 3, // 重建结算中
} AirportOwner_e;

/* 0x0101 的己方视角控制状态 */
typedef enum
{
    AIRPORT_CONTROL_OWN_FULL = 0,       // 己方完全控制
    AIRPORT_CONTROL_OWN_TEMP = 1,       // 己方临时控制
    AIRPORT_CONTROL_NOT_CONTROLLED = 2, // 己方未控制
} AirportControl_e;

/* 0x0204 攻击增益口径：
 * 当前协议发送的是小于 100 的增量，例如 50 表示 +50%，A = 1 + v/100。
 * MULT 仅保留枚举值，当前协议不会使用。
 */
typedef enum
{
    AIRPORT_ATTACK_MODE_UNKNOWN = 0,
    AIRPORT_ATTACK_MODE_ADD = 1,  // v < 100：A = 1 + v/100
    AIRPORT_ATTACK_MODE_MULT = 2, // 保留，当前不使用
} AirportAttackMode_e;

/* 无人机状态（app 派单使用，本模块暂不参与） */
typedef enum
{
    AIRPORT_DRONE_CHARGING = 0, // 充电中
    AIRPORT_DRONE_READY = 1,    // 已准备
    AIRPORT_DRONE_PUSHOUT = 2,  // 推出中
    AIRPORT_DRONE_FLYING = 3,   // 飞行中
    AIRPORT_DRONE_HAULBACK = 4, // 收回中
    AIRPORT_DRONE_LOST = 5,     // 已失联
} AirportDroneState_e;

/* 前哨位置：R/B 是场地位置，不是归属 */
typedef enum
{
    AIRPORT_TARGET_R = 0,
    AIRPORT_TARGET_B = 1,
} AirportTargetPos_e;

/* 比赛阶段归一 */
typedef enum
{
    AIRPORT_STAGE_IDLE = 0,   // 未开始/准备/自检/倒计时
    AIRPORT_STAGE_BATTLE = 1, // 比赛中
    AIRPORT_STAGE_ENDED = 2,  // 结算
} AirportGameStage_e;

/* 固定参数：由 robot_def.h 的 AIRPORT_* 宏初始化，运行期只读 */
typedef struct
{
    AirportColor_e own_color;          // 我方颜色

    uint16_t match_duration_s;         // 比赛总时间，秒
    uint16_t sortie_max_s;             // 单架次最长耗时，秒
    uint16_t return_margin_s;          // 结束前返航余量，秒
    uint16_t settle_ms;                // 重建后归属结算，毫秒
    uint16_t referee_stale_ms;         // 关键裁判命令超过此时间未更新则 STALE

    uint8_t battery_floor_single_pct;  // 单次撞击电量下限，%
    uint8_t battery_floor_double_pct;  // 双次撞击电量下限，%
    uint16_t battery_total_pct;        // 总电量，%
    uint8_t single_impact_duration_s;  // 单次撞击预计最长时间，秒
    uint8_t double_impact_duration_s;  // 双次撞击预计最长时间，秒
    uint8_t pad_count;                 // 机库/停机位总数

    uint16_t base_damage;              // 单次撞击基础伤害
    uint16_t outpost_initial_hp;       // 前哨初始血量
    uint16_t outpost_rebuild_hp;       // 前哨重建血量
    uint16_t armor_hp[3];              // 上/中/下装甲板
} AirportConfig_t;

/* 无人机实例（app 层使用） */
typedef struct
{
    AirportDroneState_e state;
    uint8_t battery_pct; // 当前电量，%
    uint8_t pad_id;      // 停机位编号
} AirportDroneInstance_t;

/* 运行态数据：由 AirportDispatchUpdate 刷新，供 app 层读取 */
typedef struct
{
    uint32_t now_ms;            // app 注入的单调时间，毫秒
    uint8_t game_progress;      // 0x0001 比赛阶段
    uint16_t stage_remain_time; // 当前阶段剩余时间，秒
    uint8_t my_robot_id;        // 本机 ID
    uint8_t winner;             // 比赛胜负

    uint16_t outpost_r_hp;      // R 阵地前哨血量（位置，非归属）
    uint16_t outpost_b_hp;      // B 阵地前哨血量
    uint16_t ally_base_hp;      // 己方基地血量
    uint16_t enemy_base_hp;     // 对方基地血量
    uint16_t ally_1_robot_hp;   // 己方 1 号重装血量
    uint16_t reserved;          // 协议保留位
    uint16_t ally_3_robot_hp;   // 己方 3 号步兵血量
    uint16_t ally_4_robot_hp;   // 己方 4 号步兵血量
    int16_t damage_difference;  // 己方总伤害 - 对方总伤害
    uint16_t ally_7_robot_hp;   // 己方 7 号哨兵血量
    uint16_t ally_control_degree;  // 己方累计控制度
    uint16_t enemy_control_degree; // 对方累计控制度

    uint32_t event_data;   // 0x0101 事件：补给区/能量机关/增益点/前哨控制
    uint32_t event_data_2; // 0x0101 事件：基地阵地/飞镖命中/RMUL 高地

    uint8_t level;              // 判罚等级
    uint8_t offending_robot_id; // 违规机器人 ID
    uint8_t count;              // 违规次数

    uint8_t dart_remaining_time; // 飞镖剩余时间，秒
    uint16_t dart_info;          // 飞镖信息位域

    uint8_t recovery_buff;      // 回血增益，%
    uint16_t cooling_buff;      // 热量冷却增益
    uint8_t defence_buff;       // 防御增益，%
    uint8_t vulnerability_buff; // 负防御增益，%
    uint16_t attack_buff;       // 攻击增益，%
} AirportRun_t;

/**
 * @brief 分析结果：app 根据它决定目标、派单和任务参数。
 *
 * 数组下标 0=R，1=B。
 * has_target=false 时 target_pos/hits_remaining/damage_per_hit 无意义。
 */
typedef struct
{
    bool has_target;                 // 是否存在合法目标
    AirportTargetPos_e target_pos;   // 选中目标位置
    uint16_t hits_remaining;         // 目标还差几次命中 H
    float damage_per_hit;            // 目标单次有效伤害 d
    float attack_multiplier;         // 我方攻击倍率 A
    AirportAttackMode_e attack_mode; // 当前协议为 ADD

    AirportOwner_e owner[2];         // 两个阵地的前哨归属
    AirportControl_e control[2];     // 两个阵地的己方控制状态
    uint16_t outpost_hp[2];          // 两个阵地的前哨血量
    uint16_t outpost_hits[2];        // 两个阵地分别还差几次
    float outpost_defense[2];        // 两个阵地的防御估计

    bool data_ready;                 // 0x0001/0x0003/0x0101/0x0204 均收到过
    bool data_fresh;                 // 上述命令均未超过 referee_stale_ms
    bool can_attack_now;             // 数据新鲜 + 比赛阶段/时间允许现在派单
} AirportAnalysis_t;

/**
 * @brief 初始化机场决策模块（内部会调用 RefereeInit(&huart6)）。
 * @note 在线状态由 rm_referee 的 daemon 维护，本模块不单独喂狗。
 */
void AirportDispatchInit(void);

/**
 * @brief 周期刷新：拷贝裁判数据并重新分析。
 * @param now_ms app 注入的单调毫秒时间，用于重建结算
 * @note 建议由 app 周期任务调用（当前 5ms 一次，可按需降频）。
 */
void AirportDispatchUpdate(uint32_t now_ms);

/* 获取运行态数据只读指针 */
const AirportRun_t *AirportDispatchGetRun(void);

/* 获取固定参数只读指针 */
const AirportConfig_t *AirportDispatchGetConfig(void);

/* 获取分析结果只读指针 */
const AirportAnalysis_t *AirportDispatchGetAnalysis(void);

/* 裁判 daemon 是否在线（RX 回调喂狗） */
bool AirportDispatchIsValid(void);

/* 比赛阶段归一：Idle / Battle / Ended */
AirportGameStage_e AirportDispatchGetStage(void);

/* 是否处于可作战阶段：有效 + 比赛中 + 未分出胜负 */
bool AirportDispatchInBattle(void);

#endif /* AIRPORT_DISPATCH_H */
