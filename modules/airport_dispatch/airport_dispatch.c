/**
 * @file airport_dispatch.c
 * @brief 机场决策：裁判数据缓存 → 攻击增益 → 前哨状态/归属 → 目标分析。
 *
 * 数据流：
 *   Update()
 *     ├─ UpdateFreshness()      每命令接收计数 → valid/STALE
 *     ├─ CopyRefereeData()      原始字段拷到 s_run
 *     ├─ UpdateAttack()         0x0204 → A → d/H
 *     ├─ UpdateControl()        0x0101 bit28-31
 *     ├─ UpdateHp()             0x0003 → 重建/防御/d/H
 *     ├─ ResolveOwnership()     重建 2.5s 结算
 *     ├─ RecalcAll()            最终 d/H
 *     └─ FillAnalysis()         目标选择 + 对外结果
 */
#include "airport_dispatch.h"

#include <string.h>
#include "robot_def.h"
#include "rm_referee.h"
#include "usart.h"

/* ======================= 常量 ======================= */

/* 0x0101 event_data 中 R/B 前哨控制状态所在的位 */
#define AIRPORT_R_CONTROL_SHIFT      28u
#define AIRPORT_B_CONTROL_SHIFT      30u
#define AIRPORT_CONTROL_MASK         0x3u

/* 0x0204 当前协议：attack_buff < 100，表示 +buff% */

/* 防御候选：0 / 25% / 50%；浮点比较容差 */
#define AIRPORT_DEFENSE_CANDIDATES   3u
#define AIRPORT_FLOAT_EPSILON        0.001f

static const float kDefenseCandidates[AIRPORT_DEFENSE_CANDIDATES] = {0.0f, 0.25f, 0.5f};

/* ======================= 内部状态 ======================= */

typedef struct
{
    uint16_t hp;                    // 当前血量
    uint16_t prev_hp;               // 上一周期血量，用于判断掉血/重建
    AirportOwner_e owner;           // 前哨归属
    AirportControl_e control;       // 0x0101 己方视角控制状态
    uint32_t settle_until_ms;       // 重建归属结算截止时间
    float defense;                  // 推断防御：0 / 0.25 / 0.5
    float damage_per_hit;           // 单次撞击有效伤害 d
    uint16_t hits_remaining;        // 还需命中次数 H
} AirportOutpostState_t;

/* 每条关键命令的接收状态：计数变化 → 新帧；超过 stale_ms → 过期 */
typedef struct
{
    uint32_t last_seq;   // 上次看到的接收计数
    uint32_t last_rx_ms; // 最近一次看到新帧的时间
    bool ever;           // 是否收到过
    bool fresh;          // 当前是否未过期
} AirportCommandState_t;

static referee_info_t *s_referee_info;
static AirportRun_t s_run;

static const AirportConfig_t s_config = {
    .own_color                = AIRPORT_COLOR,
    .match_duration_s         = AIRPORT_DURATION_TOTAL,
    .sortie_max_s             = AIRPORT_SORTIE_DURATION_MAX,
    .return_margin_s          = AIRPORT_RETURN_MARGIN_S,
    .settle_ms                = AIRPORT_SETTLE_MS,
    .referee_stale_ms         = AIRPORT_REFEREE_STALE_MS,
    .battery_floor_single_pct = AIRPORT_ELECTRICITY_FLOOR_SINGLE,
    .battery_floor_double_pct = AIRPORT_ELECTRICITY_FLOOR_DOUBLE,
    .battery_total_pct        = AIRPORT_ELECTRICITY_TOTAL,
    .single_impact_duration_s = AIRPORT_IMPACT_DURATION_SINGLE,
    .double_impact_duration_s = AIRPORT_IMPACT_DURATION_DOUBLE,
    .pad_count                = AIRPORT_PAD_AMOUNT_TOTAL,
    .base_damage              = AIRPORT_DAMAGE_BASE,
    .outpost_initial_hp       = AIRPORT_OUTPOST_INITIAL_HP,
    .outpost_rebuild_hp       = AIRPORT_OUTPOST_REBUILD_HP,
    .armor_hp                 = {AIRPORT_ARMOUR_U, AIRPORT_ARMOUR_M, AIRPORT_ARMOUR_L},
};

static AirportOutpostState_t s_outposts[2]; // 0=R, 1=B
static AirportAttackMode_e s_attack_mode;   // 当前协议固定为 ADD
static float s_attack_multiplier;           // 攻击倍率 A = 1 + buff/100
static AirportAnalysis_t s_analysis;        // 对外分析结果

static AirportCommandState_t s_cmd[REFEREE_CMD_COUNT];

/* 血量是否已经用第一帧有效数据初始化，避免把开机全 0 误判为掉血 */
static bool s_hp_seen;

/* ======================= 小工具 ======================= */

/* 浮点绝对值，避免为了一个 abs 引入 math.h */
static float AirportAbsF(float x)
{
    return (x < 0.0f) ? -x : x;
}

/* 把协议控制值限制在 0~2，防止异常位值进入状态机 */
static uint8_t AirportClampControl(uint8_t control)
{
    return (control > AIRPORT_CONTROL_NOT_CONTROLLED)
               ? AIRPORT_CONTROL_NOT_CONTROLLED
               : control;
}

/**
 * @brief 根据每条命令的接收计数刷新 ever/fresh。
 *
 * 计数在 rm_referee 的解析回调里递增；这里以 app 注入的 now_ms
 * 作为时间基准，不依赖中断里的系统时间。
 */
static void AirportUpdateFreshness(uint32_t now_ms)
{
    uint8_t i;

    for (i = 0; i < REFEREE_CMD_COUNT; ++i)
    {
        AirportCommandState_t *cmd = &s_cmd[i];
        uint32_t seq = RefereeGetCommandCounter((RefereeCommand_e)i);

        if (seq != cmd->last_seq)
        {
            cmd->last_seq = seq;
            cmd->last_rx_ms = now_ms;
            cmd->ever = true;
            cmd->fresh = true;
        }
        else if (cmd->ever)
        {
            cmd->fresh = (uint32_t)(now_ms - cmd->last_rx_ms) <=
                         s_config.referee_stale_ms;
        }
    }
}

/* 0x0001/0x0003/0x0101/0x0204 是否都收到过 */
static bool AirportAllCommandsReady(void)
{
    uint8_t i;

    for (i = 0; i < REFEREE_CMD_COUNT; ++i)
    {
        if (!s_cmd[i].ever)
            return false;
    }
    return true;
}

/* 关键命令是否全部未过期 */
static bool AirportAllCommandsFresh(void)
{
    uint8_t i;

    for (i = 0; i < REFEREE_CMD_COUNT; ++i)
    {
        if (!s_cmd[i].fresh)
            return false;
    }
    return true;
}

/* ======================= d/H 计算 ======================= */

/**
 * @brief 重算单个前哨的 d/H。
 *
 * d = base_damage × A × (1 - defense)
 * H = ceil(hp / d)
 */
static void AirportRecalcOutpost(AirportOutpostState_t *outpost)
{
    outpost->damage_per_hit =
        (float)s_config.base_damage * s_attack_multiplier * (1.0f - outpost->defense);

    if (outpost->hp == 0)
    {
        outpost->hits_remaining = 0;
        return;
    }

    /* 先取整数商，剩余血皮 > epsilon 时再补一次，避免浮点 ceil 依赖 */
    outpost->hits_remaining = (uint16_t)((float)outpost->hp / outpost->damage_per_hit);
    if ((float)outpost->hp - (float)outpost->hits_remaining * outpost->damage_per_hit >
        AIRPORT_FLOAT_EPSILON)
        outpost->hits_remaining++;
}

/* 重算 R/B 两个前哨 */
static void AirportRecalcAll(void)
{
    AirportRecalcOutpost(&s_outposts[0]);
    AirportRecalcOutpost(&s_outposts[1]);
}

/* ======================= 攻击增益 ======================= */

/**
 * @brief 更新攻击倍率 A，并重算两个前哨的 d/H。
 *
 * 当前协议：attack_buff 是小于 100 的增量，50 表示 +50%。
 *   A = 1 + attack_buff / 100
 *   buff = 0 时 A = 1（无增益）
 */
static void AirportUpdateAttack(uint16_t attack_buff)
{
    s_attack_mode = AIRPORT_ATTACK_MODE_ADD;
    s_attack_multiplier = 1.0f + (float)attack_buff / 100.0f;
    AirportRecalcAll();
}

/* ======================= 前哨初始化 ======================= */

/**
 * @brief 初始化两个前哨：血量、归属、控制、防御。
 *
 * 比赛开始时双方各完全控制己方一侧前哨阵地：
 *   红方：R=OWN, B=ENEMY
 *   蓝方：R=ENEMY, B=OWN
 */
static void AirportInitOutposts(void)
{
    uint8_t i;

    for (i = 0; i < 2; ++i)
    {
        s_outposts[i].hp = s_config.outpost_initial_hp;
        s_outposts[i].prev_hp = s_outposts[i].hp;
        s_outposts[i].control = AIRPORT_CONTROL_NOT_CONTROLLED;
        s_outposts[i].settle_until_ms = 0;
        s_outposts[i].defense = 0.0f;
    }

    if (s_config.own_color == AIRPORT_COLOR_RED)
    {
        s_outposts[0].owner = AIRPORT_OWNER_OWN;
        s_outposts[1].owner = AIRPORT_OWNER_ENEMY;
    }
    else
    {
        s_outposts[0].owner = AIRPORT_OWNER_ENEMY;
        s_outposts[1].owner = AIRPORT_OWNER_OWN;
    }

    AirportRecalcAll();
}

/* ======================= 控制状态 ======================= */

/**
 * @brief 从 0x0101 event_data 提取 R/B 前哨控制状态。
 *
 * bit28-29 = R 阵地，bit30-31 = B 阵地；
 * 0 己方完全 / 1 己方临时 / 2 己方未控制。
 * @note 本函数只更新 control；归属校正由 AirportApplyControlOwnership 处理。
 */
static void AirportUpdateControl(const AirportRun_t *run)
{
    uint8_t r_control;
    uint8_t b_control;

    /* 0x0101 还没到时保持初始控制态，避免把 0 当成“己方完全控制” */
    if (!s_cmd[REFEREE_CMD_EVENT_DATA].ever)
        return;

    r_control = (uint8_t)((run->event_data >> AIRPORT_R_CONTROL_SHIFT) & AIRPORT_CONTROL_MASK);
    b_control = (uint8_t)((run->event_data >> AIRPORT_B_CONTROL_SHIFT) & AIRPORT_CONTROL_MASK);

    s_outposts[0].control = (AirportControl_e)AirportClampControl(r_control);
    s_outposts[1].control = (AirportControl_e)AirportClampControl(b_control);
}

/* ======================= 防御反推 ======================= */

/**
 * @brief 用血量差反推对方前哨防御。
 *
 * ΔHP = base_damage × A × (1 - defense) × n，n 必须接近正整数。
 * 候选 0/25%/50%：只有一个候选取它，多个候选取最大（保守），
 * 没有候选保持上次估计。
 * @note 其他兵种造成的掉血也会进入这里，后续应由 app 提供归因标志。
 */
static void AirportEstimateDefense(AirportOutpostState_t *outpost, uint16_t delta_hp)
{
    float best_defense = -1.0f;
    bool found = false;
    uint8_t i;

    for (i = 0; i < AIRPORT_DEFENSE_CANDIDATES; ++i)
    {
        float defense = kDefenseCandidates[i];
        float damage = (float)s_config.base_damage * s_attack_multiplier * (1.0f - defense);
        float hits;
        float nearest_hits;

        hits = (float)delta_hp / damage;
        nearest_hits = (float)(int32_t)(hits + 0.5f);

        if (hits >= 0.5f && AirportAbsF(hits - nearest_hits) < AIRPORT_FLOAT_EPSILON)
        {
            if (!found || defense > best_defense)
                best_defense = defense;
            found = true;
        }
    }

    if (found)
        outpost->defense = best_defense;

    AirportRecalcOutpost(outpost);
}

/* ======================= 血量/重建 ======================= */

/**
 * @brief 前哨被击毁后重建：归属先置 UNKNOWN，等 settle_ms 后结算。
 *
 * 结算使用截止时的最新控制状态，而不是重建瞬间的控制值；
 * 这样 1Hz 控制状态跟上后仍能正确判断。
 */
static void AirportHandleRebuild(AirportOutpostState_t *outpost, uint32_t now_ms)
{
    outpost->owner = AIRPORT_OWNER_UNKNOWN;
    outpost->settle_until_ms = now_ms + s_config.settle_ms;
}

/* 前哨被击毁：归属置 NONE，等待重建 */
static void AirportHandleDestroyed(AirportOutpostState_t *outpost)
{
    outpost->owner = AIRPORT_OWNER_NONE;
}

/**
 * @brief 更新单个前哨的血量，并处理重建/掉血/击毁。
 *
 * - 血量上升：重建；
 * - 血量下降：防御反推；
 * - 血量归零：归属 NONE；
 * - 最后重算 d/H。
 */
static void AirportUpdateSingleOutpostHp(uint8_t pos,
                                         uint16_t new_hp,
                                         uint32_t now_ms)
{
    AirportOutpostState_t *outpost = &s_outposts[pos];
    uint16_t old_hp = outpost->hp;

    if (new_hp > old_hp)
    {
        AirportHandleRebuild(outpost, now_ms);
    }
    else if (new_hp < old_hp)
    {
        AirportEstimateDefense(outpost, (uint16_t)(old_hp - new_hp));
    }

    outpost->hp = new_hp;
    outpost->prev_hp = old_hp;

    if (new_hp == 0)
        AirportHandleDestroyed(outpost);

    AirportRecalcOutpost(outpost);
}

/**
 * @brief 0x0003 血量更新入口。
 *
 * 第一次收到血量时只做初始化，避免把“初始值 → 0”误判成掉血；
 * 之后才进入重建/防御状态机。
 */
static void AirportUpdateHp(const AirportRun_t *run)
{
    uint8_t i;

    if (!s_hp_seen)
    {
        if (run->outpost_r_hp == 0 && run->outpost_b_hp == 0)
            return;

        s_hp_seen = true;
        s_outposts[0].hp = run->outpost_r_hp;
        s_outposts[1].hp = run->outpost_b_hp;

        for (i = 0; i < 2; ++i)
        {
            s_outposts[i].prev_hp = s_outposts[i].hp;
            if (s_outposts[i].hp == 0)
                AirportHandleDestroyed(&s_outposts[i]);
            AirportRecalcOutpost(&s_outposts[i]);
        }
        return;
    }

    AirportUpdateSingleOutpostHp(0, run->outpost_r_hp, run->now_ms);
    AirportUpdateSingleOutpostHp(1, run->outpost_b_hp, run->now_ms);
}

/* ======================= 归属结算 ======================= */

/**
 * @brief 重建归属结算。
 *
 * 等 settle_ms 后使用“截止时最新”的控制状态：
 *   0 → 己方；2 → 敌方；1 → 临时控制竞态，保持 UNKNOWN 继续等待。
 *
 * 不在重建瞬间冻结控制值，避免 1Hz 控制状态尚未跟上时判错。
 */
static void AirportResolveOutpostOwnership(AirportOutpostState_t *outpost, uint32_t now_ms)
{
    if (outpost->hp == 0)
    {
        outpost->owner = AIRPORT_OWNER_NONE;
        return;
    }

    if (outpost->owner != AIRPORT_OWNER_UNKNOWN)
        return;

    if ((int32_t)(now_ms - outpost->settle_until_ms) < 0)
        return;

    /* 控制状态过期时不用旧值结算，等 0x0101 新帧 */
    if (!s_cmd[REFEREE_CMD_EVENT_DATA].fresh)
        return;

    switch (outpost->control)
    {
    case AIRPORT_CONTROL_OWN_FULL:
        outpost->owner = AIRPORT_OWNER_OWN;
        break;
    case AIRPORT_CONTROL_NOT_CONTROLLED:
        outpost->owner = AIRPORT_OWNER_ENEMY;
        break;
    case AIRPORT_CONTROL_OWN_TEMP:
    default:
        /* 临时控制存在竞态：保持 UNKNOWN，后续用最新控制值继续判断 */
        break;
    }
}

/* 对 R/B 两个前哨执行重建结算 */
static void AirportResolveOwnership(uint32_t now_ms)
{
    AirportResolveOutpostOwnership(&s_outposts[0], now_ms);
    AirportResolveOutpostOwnership(&s_outposts[1], now_ms);
}

/**
 * @brief 正常期用控制状态校正归属。
 *
 * 0x0101 己方视角：
 *   c==0 己方完全控制 → 归属我方；
 *   c==1 己方临时控制 → 归属敌方（打掉即可完成翻转）；
 *   c==2 己方未控制   → 保持记忆归属，不能推断为敌方。
 *
 * 只在比赛进行中、非重建结算期（owner != UNKNOWN）生效；
 * 控制状态过期时不动，避免旧数据把归属翻错。
 */
static void AirportApplyControlOwnership(AirportOutpostState_t *outpost)
{
    if (s_run.game_progress != 4)
        return;
    if (outpost->hp == 0)
        return;
    if (outpost->owner == AIRPORT_OWNER_UNKNOWN)
        return;
    if (!s_cmd[REFEREE_CMD_EVENT_DATA].fresh)
        return;

    switch (outpost->control)
    {
    case AIRPORT_CONTROL_OWN_FULL:
        outpost->owner = AIRPORT_OWNER_OWN;
        break;
    case AIRPORT_CONTROL_OWN_TEMP:
        outpost->owner = AIRPORT_OWNER_ENEMY;
        break;
    case AIRPORT_CONTROL_NOT_CONTROLLED:
    default:
        /* 保持记忆归属；敌方完全/临时控制无法从单帧区分 */
        break;
    }
}

static void AirportApplyControlOwnershipAll(void)
{
    AirportApplyControlOwnership(&s_outposts[0]);
    AirportApplyControlOwnership(&s_outposts[1]);
}

/* ======================= 目标选择 ======================= */

/* 己方一侧的数组下标：红方 R=0，蓝方 B=1 */
static uint8_t AirportOwnSide(void)
{
    return (s_config.own_color == AIRPORT_COLOR_RED) ? 0 : 1;
}

/**
 * @brief 目标是否合法。
 *
 * 必须同时满足：
 *   - 前哨归属敌方；
 *   - 前哨存活；
 *   - 己方没有完全控制该阵地（完全控制时打掉不会转移控制权）。
 */
static bool AirportTargetLegal(uint8_t pos)
{
    const AirportOutpostState_t *outpost = &s_outposts[pos];

    return outpost->owner == AIRPORT_OWNER_ENEMY &&
           outpost->hp > 0 &&
           outpost->control != AIRPORT_CONTROL_OWN_FULL;
}

/**
 * @brief 选择目标：group → H 小 → 己方一侧优先。
 *
 * 合法目标只可能是：
 *   - 己方临时控制（group 0，打掉完成翻转）
 *   - 己方未控制 + 敌方（group 1，打掉剥夺基地防御）
 * 所以 group 只需判断 control 是否为 OWN_TEMP。
 *
 * @return 0=R, 1=B, -1=无合法目标
 */
static int AirportChooseTarget(void)
{
    uint8_t own_side = AirportOwnSide();
    int best = -1;
    uint8_t best_group = 0;
    uint16_t best_hits = 0;
    uint8_t best_side = 0;
    uint8_t i;

    /* 血量和控制位必须都新鲜，否则初始 owner/control 可能误导目标选择 */
    if (!s_cmd[REFEREE_CMD_GAME_ROBOT_HP].fresh ||
        !s_cmd[REFEREE_CMD_EVENT_DATA].fresh)
        return -1;

    for (i = 0; i < 2; ++i)
    {
        uint8_t group;
        uint8_t side;
        uint16_t hits;

        if (!AirportTargetLegal(i))
            continue;

        group = (s_outposts[i].control == AIRPORT_CONTROL_OWN_TEMP) ? 0 : 1;
        side = (i == own_side) ? 0 : 1;
        hits = s_outposts[i].hits_remaining;

        if (best < 0 ||
            group < best_group ||
            (group == best_group && hits < best_hits) ||
            (group == best_group && hits == best_hits && side < best_side))
        {
            best = i;
            best_group = group;
            best_hits = hits;
            best_side = side;
        }
    }

    return best;
}

/* ======================= 时间门控 ======================= */

/* 最晚发射时刻：总时长 - 单架次耗时 - 返航余量 */
static uint32_t AirportLatestLaunchS(void)
{
    if (s_config.sortie_max_s + s_config.return_margin_s >= s_config.match_duration_s)
        return 0;

    return s_config.match_duration_s -
           s_config.sortie_max_s -
           s_config.return_margin_s;
}

/* 比赛已经进行的时间（秒） */
static uint32_t AirportElapsedS(const AirportRun_t *run)
{
    return s_config.match_duration_s - run->stage_remain_time;
}

/**
 * @brief 当前是否允许派单。
 *
 * 条件：比赛中 + 剩余时间 >= 返航余量 + 未超过最晚发射时刻。
 */
static bool AirportCanAttackNow(const AirportRun_t *run)
{
    if (run->game_progress != 4)
        return false;

    return AirportElapsedS(run) <= AirportLatestLaunchS();
}

/* ======================= 分析结果 ======================= */

/**
 * @brief 填充对外分析结果。
 *
 * 包含：
 *   - 两个阵地的 owner/control/hp/H/defense；
 *   - 攻击模式/倍率；
 *   - 选中目标及 H/d；
 *   - 数据 ready/fresh 与当前是否允许派单。
 */
static void AirportFillAnalysis(void)
{
    int target;
    uint8_t i;

    s_analysis.data_ready = AirportAllCommandsReady();
    s_analysis.data_fresh = AirportAllCommandsFresh();

    s_analysis.attack_mode = s_attack_mode;
    s_analysis.attack_multiplier = s_attack_multiplier;

    for (i = 0; i < 2; ++i)
    {
        s_analysis.owner[i] = s_outposts[i].owner;
        s_analysis.control[i] = s_outposts[i].control;
        s_analysis.outpost_hp[i] = s_outposts[i].hp;
        s_analysis.outpost_hits[i] = s_outposts[i].hits_remaining;
        s_analysis.outpost_defense[i] = s_outposts[i].defense;
    }

    target = AirportChooseTarget();
    if (target >= 0)
    {
        s_analysis.has_target = true;
        s_analysis.target_pos = (AirportTargetPos_e)target;
        s_analysis.hits_remaining = s_outposts[target].hits_remaining;
        s_analysis.damage_per_hit = s_outposts[target].damage_per_hit;
    }
    else
    {
        s_analysis.has_target = false;
        s_analysis.target_pos = AIRPORT_TARGET_R;
        s_analysis.hits_remaining = 0;
        s_analysis.damage_per_hit = 0.0f;
    }

    s_analysis.can_attack_now = s_analysis.data_fresh &&
                                s_hp_seen &&
                                AirportCanAttackNow(&s_run);
}

/* ======================= 裁判数据接入 ======================= */

/**
 * @brief 把 2027 裁判字段复制到 s_run。
 *
 * 这里只做数据搬运，不计算；字段含义见 rm_referee.h / referee_protocol.h。
 */
static void AirportCopyRefereeData(void)
{
    s_run.game_progress        = s_referee_info->GameState.game_progress;
    s_run.stage_remain_time    = s_referee_info->GameState.stage_remain_time;
    s_run.winner               = s_referee_info->GameResult.winner;

    s_run.outpost_r_hp         = s_referee_info->GameRobotHP.outpost_R_HP;
    s_run.outpost_b_hp         = s_referee_info->GameRobotHP.outpost_B_HP;
    s_run.ally_base_hp         = s_referee_info->GameRobotHP.ally_base_HP;
    s_run.enemy_base_hp        = s_referee_info->GameRobotHP.enemy_base_HP;
    s_run.ally_1_robot_hp      = s_referee_info->GameRobotHP.ally_1_robot_HP;
    s_run.reserved             = s_referee_info->GameRobotHP.reserved;
    s_run.ally_3_robot_hp      = s_referee_info->GameRobotHP.ally_3_robot_HP;
    s_run.ally_4_robot_hp      = s_referee_info->GameRobotHP.ally_4_robot_HP;
    s_run.damage_difference    = s_referee_info->GameRobotHP.damage_difference;
    s_run.ally_7_robot_hp      = s_referee_info->GameRobotHP.ally_7_robot_HP;
    s_run.ally_control_degree  = s_referee_info->GameRobotHP.ally_control_degree;
    s_run.enemy_control_degree = s_referee_info->GameRobotHP.enemy_control_degree;

    s_run.event_data           = s_referee_info->EventData.event_data;
    s_run.event_data_2         = s_referee_info->EventData.event_data_2;

    s_run.level                = s_referee_info->RefereeWarning.level;
    s_run.offending_robot_id   = s_referee_info->RefereeWarning.offending_robot_id;
    s_run.count                = s_referee_info->RefereeWarning.count;

    s_run.dart_remaining_time  = s_referee_info->DartInfo.dart_remaining_time;
    s_run.dart_info            = s_referee_info->DartInfo.dart_info;

    s_run.recovery_buff        = s_referee_info->BuffMusk.recovery_buff;
    s_run.cooling_buff         = s_referee_info->BuffMusk.cooling_buff;
    s_run.defence_buff         = s_referee_info->BuffMusk.defence_buff;
    s_run.vulnerability_buff   = s_referee_info->BuffMusk.vulnerability_buff;
    s_run.attack_buff          = s_referee_info->BuffMusk.attack_buff;

    s_run.my_robot_id          = s_referee_info->GameRobotState.robot_id;
}

/* ======================= 公共接口 ======================= */

/**
 * @brief 初始化机场决策模块。
 *
 * 启动裁判系统串口（huart4 / UART4），清空运行态/命令接收状态，初始化攻击和前哨。
 * @note 本函数不调用 Update，因为 first Update 需要 app 注入 now_ms。
 */
void AirportDispatchInit(void)
{
    uint8_t i;

    s_referee_info = RefereeInit(&huart4);

    memset(&s_run, 0, sizeof(s_run));
    memset(&s_analysis, 0, sizeof(s_analysis));
    memset(s_cmd, 0, sizeof(s_cmd));

    /* 以当前计数为基线：Init 之后的新帧才计为 ever/fresh */
    for (i = 0; i < REFEREE_CMD_COUNT; ++i)
        s_cmd[i].last_seq = RefereeGetCommandCounter((RefereeCommand_e)i);

    s_hp_seen = false;
    s_attack_mode = AIRPORT_ATTACK_MODE_ADD;
    s_attack_multiplier = 1.0f;

    AirportInitOutposts();
}

/**
 * @brief 周期刷新并重新分析。
 * @param now_ms app 注入的单调毫秒时间
 *
 * 顺序很重要：
 *   1. 刷新每条命令的 ever/fresh（STALE 判断）；
 *   2. 拷贝裁判数据；
 *   3. 更新攻击倍率 A；
 *   4. 更新控制状态；
 *   5. 更新血量/重建/防御；
 *   6. 结算重建归属；
 *   7. 正常期按控制状态校正归属；
 *   8. 最终重算 d/H；
 *   9. 选择目标并填 analysis。
 */
void AirportDispatchUpdate(uint32_t now_ms)
{
    s_run.now_ms = now_ms;
    AirportUpdateFreshness(now_ms);
    AirportCopyRefereeData();

    AirportUpdateAttack(s_run.attack_buff);
    AirportUpdateControl(&s_run);
    AirportUpdateHp(&s_run);
    AirportResolveOwnership(s_run.now_ms);
    AirportApplyControlOwnershipAll();
    AirportRecalcAll();
    AirportFillAnalysis();
}

/* 运行态只读接口 */
const AirportRun_t *AirportDispatchGetRun(void)
{
    return &s_run;
}

/* 固定参数只读接口 */
const AirportConfig_t *AirportDispatchGetConfig(void)
{
    return &s_config;
}

/* 分析结果只读接口 */
const AirportAnalysis_t *AirportDispatchGetAnalysis(void)
{
    return &s_analysis;
}

/**
 * @brief 裁判数据是否有效。
 * @note 依赖 rm_referee 的 daemon：只有真正收到过裁判帧才在线。
 */
bool AirportDispatchIsValid(void)
{
    return RefereeIsOnline();
}

/* 比赛阶段归一：4=比赛中，5=结算，其余=未开始 */
AirportGameStage_e AirportDispatchGetStage(void)
{
    switch (s_run.game_progress)
    {
    case 4:
        return AIRPORT_STAGE_BATTLE;
    case 5:
        return AIRPORT_STAGE_ENDED;
    default:
        return AIRPORT_STAGE_IDLE;
    }
}

/* 可作战：有效 + 比赛中 + 未分出胜负 */
bool AirportDispatchInBattle(void)
{
    if (!AirportDispatchIsValid())
        return false;
    if (AirportDispatchGetStage() != AIRPORT_STAGE_BATTLE)
        return false;
    if (s_run.winner != 0)
        return false;
    return true;
}
