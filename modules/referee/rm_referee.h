#ifndef RM_REFEREE_H
#define RM_REFEREE_H

#include <stdbool.h>
#include "usart.h"
#include "referee_protocol.h"
#include "bsp_usart.h"

#pragma pack(1)

/* 2027 裁判系统接收数据缓存。
 *
 * 每个成员对应一条命令的 data 段，字段语义/单位见 referee_protocol.h。
 * 常用字段：
 *   - GameState.game_progress / stage_remain_time：比赛阶段/剩余时间
 *   - GameRobotHP.outpost_R_HP / outpost_B_HP：R/B 阵地前哨血量
 *   - EventData.event_data：bit28-29=R 控制，bit30-31=B 控制
 *   - BuffMusk.attack_buff：0x0204 攻击增益
 *
 * 注意：本结构不包含任何 UI/整车模式信息，机场决策只需要裁判字段。 */
typedef struct
{
    xFrameHeader FrameHeader;
    uint16_t CmdID;

    ext_game_state_t GameState;                 // 0x0001
    ext_game_result_t GameResult;               // 0x0002
    ext_game_robot_HP_t GameRobotHP;            // 0x0003
    ext_event_data_t EventData;                 // 0x0101
    referee_warning_t RefereeWarning;           // 0x0104
    dart_info_t DartInfo;                       // 0x0105
    ext_game_robot_state_t GameRobotState;      // 0x0201
    ext_power_heat_data_t PowerHeatData;        // 0x0202
    ext_game_robot_pos_t GameRobotPos;          // 0x0203
    ext_buff_musk_t BuffMusk;                   // 0x0204
    ext_robot_hurt_t RobotHurt;                 // 0x0206
    ext_shoot_data_t ShootData;                 // 0x0207
    projectile_allowance_t ProjectileAllowance; // 0x0208
    rfid_status_t RfidStatus;                   // 0x0209
    dart_client_cmd_t DartClientCmd;            // 0x020A
    ground_robot_position_t GroundRobotPosition;// 0x020B
    radar_mark_data_t RadarMarkData;            // 0x020C
    sentry_info_t SentryInfo;                   // 0x020D
    radar_info_t RadarInfo;                     // 0x020E

    Communicate_ReceiveData_t ReceiveData;      // 0x0301

    map_command_t MapCommand;                   // 0x0303
    map_robot_data_t MapRadarData;              // 0x0305
    map_data_t MapPathData;                     // 0x0307
    custom_info_t MapCustomInfo;                // 0x0308

    robot_custom_data_2_t RobotCustomData;      // 0x0310
    robot_custom_data_t CustomClientCmd;        // 0x0311

    radar_enemy_position_t RadarEnemyPosition;  // 0x0A01
    radar_enemy_hp_t RadarEnemyHP;              // 0x0A02
    radar_enemy_ammo_t RadarEnemyAmmo;          // 0x0A03
    radar_enemy_macro_t RadarEnemyMacro;        // 0x0A04
    radar_enemy_buff_t RadarEnemyBuff;          // 0x0A05
    radar_enemy_key_t RadarEnemyKey;            // 0x0A06
} referee_info_t;

#pragma pack()

/**
 * @brief 初始化裁判系统串口（电源管理模块链路）。
 * @param referee_usart_handle 通常为 &huart6
 */
referee_info_t *RefereeInit(UART_HandleTypeDef *referee_usart_handle);

/**
 * @brief 发送裁判系统上行数据（0x0301/UI）。
 */
void RefereeSend(uint8_t *send, uint16_t tx_len);

/**
 * @brief 裁判系统数据是否在线。
 * @note  daemon 在 RX 回调里喂狗，DaemonTask 超时后返回 false。
 *       与 app 是否调用 Update 无关，只反映“是否真的收到裁判帧”。
 */
bool RefereeIsOnline(void);

/* 机场决策关注的关键命令，用于判断单条命令是否 STALE */
typedef enum
{
    REFEREE_CMD_GAME_STATE = 0, // 0x0001
    REFEREE_CMD_GAME_ROBOT_HP,  // 0x0003
    REFEREE_CMD_EVENT_DATA,     // 0x0101
    REFEREE_CMD_BUFF_MUSK,      // 0x0204
    REFEREE_CMD_COUNT,
} RefereeCommand_e;

/**
 * @brief 获取某条关键命令的接收计数。
 * @note  每成功解析一帧该命令加 1；上层比较两次计数是否变化，
 *        即可判断“是否收到新帧”，无需在中断里依赖系统时间。
 */
uint32_t RefereeGetCommandCounter(RefereeCommand_e cmd);

/**
 * @brief 获取某条关键命令最近一次收到时的 HAL tick(毫秒)
 * @note  供上层按真实接收时刻判断 STALE, 手动模式/任务暂停期间也不会误判新鲜。
 */
uint32_t RefereeGetCommandTick(RefereeCommand_e cmd);

#endif /* RM_REFEREE_H */
