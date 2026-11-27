/**
 * @file referee_protocol.h
 * @brief RoboMaster 2027 通信协议 V1.0.0（20261029）串口协议定义。
 *
 * 与 2022 版的主要变化：
 *   - 删除 0x0102/0x0103/0x0205；
 *   - 新增 0x0104/0x0105、0x0208~0x020E、0x0303/0x0305/0x0307/0x0308、
 *     0x0310/0x0311、0x0A01~0x0A06；
 *   - 0x0003 改为 24 字节，0x0101 改为 8 字节；
 *   - 0x0201/0x0202/0x0203/0x0204/0x0206 字段与长度调整；
 *   - data_length 必须按小端 u16 解析，0x0310 可达 300 字节。
 *
 * 所有多字节字段均为小端；结构体统一 #pragma pack(1)，可直接 memcpy 解析。
 */
#ifndef referee_protocol_H
#define referee_protocol_H

#include "stdint.h"

#define REFEREE_SOF 0xA5          // 帧头固定 0xA5
#define Robot_Red 0               // 红方
#define Robot_Blue 1              // 蓝方

#define Communicate_Data_LEN 5    // 0x0301 自定义交互数据长度
#define REFEREE_DATA_MAX_LEN 300  // 单帧 data 最大长度（0x0310）
#define ROBOT_INTERACTION_DATA_MAX_LEN 112 // 0x0301 内容段最大长度

#pragma pack(1)

/* 一帧的字节偏移：帧头 5B + cmd_id 2B + data + CRC16 2B */
typedef enum
{
    FRAME_HEADER_Offset = 0,
    CMD_ID_Offset = 5,
    DATA_Offset = 7,
} JudgeFrameOffset_e;

/* 帧结构各段长度 */
typedef enum
{
    LEN_HEADER = 5,  // SOF + data_length(u16) + seq + CRC8
    LEN_CMDID = 2,   // cmd_id u16
    LEN_TAIL = 2,    // CRC16
    LEN_CRC8 = 4,    // CRC8 覆盖 SOF + data_length + seq
} JudgeFrameLength_e;

/* 帧头内部偏移 */
typedef enum
{
    SOF = 0,         // 起始字节 0xA5
    DATA_LENGTH = 1, // data_length 低字节，高字节在 +2
    SEQ = 3,         // 包序号
    CRC8 = 4,        // 帧头 CRC8
} FrameHeaderOffset_e;

/* 帧头：与 2022 版布局相同，但 data_length 必须按 u16 读 */
typedef struct
{
    uint8_t SOF;
    uint16_t DataLength;
    uint8_t Seq;
    uint8_t CRC8;
} xFrameHeader;

/* 2027 命令码 */
typedef enum
{
    ID_game_state = 0x0001,                 // 比赛状态
    ID_game_result = 0x0002,                // 比赛结果
    ID_game_robot_survivors = 0x0003,       // 机器人血量（24B）
    ID_event_data = 0x0101,                 // 场地事件（8B）
    ID_referee_warning = 0x0104,            // 裁判警告
    ID_dart_info = 0x0105,                  // 飞镖发射相关
    ID_game_robot_state = 0x0201,           // 机器人性能体系
    ID_power_heat_data = 0x0202,            // 缓冲能量/射击热量
    ID_game_robot_pos = 0x0203,             // 机器人位置
    ID_buff_musk = 0x0204,                  // 机器人增益
    ID_robot_hurt = 0x0206,                 // 伤害状态
    ID_shoot_data = 0x0207,                 // 实时射击
    ID_projectile_allowance = 0x0208,       // 允许发弹量/金币
    ID_rfid_status = 0x0209,                // RFID 状态
    ID_dart_client_cmd = 0x020A,            // 飞镖选手端指令
    ID_ground_robot_position = 0x020B,      // 地面机器人位置（哨兵）
    ID_radar_mark_data = 0x020C,            // 雷达标记进度
    ID_sentry_info = 0x020D,                // 哨兵自主决策同步
    ID_radar_info = 0x020E,                 // 雷达自主决策同步
    ID_student_interactive = 0x0301,        // 机器人交互数据
    ID_map_command = 0x0303,                // 小地图指令
    ID_map_radar_data = 0x0305,             // 小地图雷达数据
    ID_map_path_data = 0x0307,              // 小地图路径
    ID_map_custom_info = 0x0308,            // 小地图自定义消息
    ID_robot_custom_data = 0x0310,           // 图传链路：机器人→自定义终端
    ID_custom_client_cmd = 0x0311,          // 图传链路：自定义终端→机器人
    ID_radar_enemy_position = 0x0A01,       // 雷达：对方位置
    ID_radar_enemy_hp = 0x0A02,             // 雷达：对方血量
    ID_radar_enemy_ammo = 0x0A03,           // 雷达：对方发弹量
    ID_radar_enemy_macro = 0x0A04,          // 雷达：对方宏观状态
    ID_radar_enemy_buff = 0x0A05,           // 雷达：对方增益
    ID_radar_enemy_key = 0x0A06,            // 雷达：对方干扰波密钥
} CmdID_e;

/* 各命令 data_length（2027 表 1-5），解析时先校验再 memcpy */
typedef enum
{
    LEN_game_state = 11,
    LEN_game_result = 1,
    LEN_game_robot_HP = 24,
    LEN_event_data = 8,
    LEN_referee_warning = 3,
    LEN_dart_info = 3,
    LEN_game_robot_state = 17,
    LEN_power_heat_data = 14,
    LEN_game_robot_pos = 12,
    LEN_buff_musk = 7,
    LEN_robot_hurt = 7,
    LEN_shoot_data = 7,
    LEN_projectile_allowance = 8,
    LEN_rfid_status = 6,
    LEN_dart_client_cmd = 6,
    LEN_ground_robot_position = 40,
    LEN_radar_mark_data = 2,
    LEN_sentry_info = 14,
    LEN_radar_info = 8,
    LEN_map_command = 12,
    LEN_map_radar_data = 48,
    LEN_map_path_data = 105,
    LEN_map_custom_info = 34,
    LEN_robot_custom_data = 300,
    LEN_custom_client_cmd = 60,
    LEN_radar_enemy_position = 24,
    LEN_radar_enemy_hp = 12,
    LEN_radar_enemy_ammo = 10,
    LEN_radar_enemy_macro = 12,
    LEN_radar_enemy_buff = 47,
    LEN_radar_enemy_key = 6,
    LEN_interactive_header = 6, // 0x0301 内容头：data_cmd_id + sender + receiver
} JudgeDataLength_e;

/* 0x0001 比赛状态，11 字节 */
typedef struct
{
    uint8_t game_type : 4;       // 比赛类型
    uint8_t game_progress : 4;   // 0 未开始 / 1 准备 / 2 自检 / 3 倒计时 / 4 比赛中 / 5 结算
    uint16_t stage_remain_time;  // 当前阶段剩余时间，秒
    uint64_t SyncTimeStamp;      // UNIX 时间，NTP 生效后有效
} ext_game_state_t;

/* 0x0002 比赛结果，1 字节 */
typedef struct
{
    uint8_t winner; // 0 平局 / 1 红胜 / 2 蓝胜
} ext_game_result_t;

/* 0x0003 血量，24 字节 */
typedef struct
{
    uint16_t ally_1_robot_HP;      // 己方 1 号重装血量
    uint16_t reserved;             // 保留
    uint16_t ally_3_robot_HP;      // 己方 3 号步兵血量
    uint16_t ally_4_robot_HP;      // 己方 4 号步兵血量
    int16_t damage_difference;     // 己方总伤害 - 对方总伤害
    uint16_t ally_7_robot_HP;      // 己方 7 号哨兵血量
    uint16_t outpost_R_HP;         // R 阵地前哨血量（位置，不是归属）
    uint16_t ally_base_HP;         // 己方基地血量
    uint16_t outpost_B_HP;         // B 阵地前哨血量（位置，不是归属）
    uint16_t enemy_base_HP;        // 对方基地血量
    uint16_t ally_control_degree;  // 己方累计控制度
    uint16_t enemy_control_degree; // 对方累计控制度
} ext_game_robot_HP_t;

/* 0x0101 场地事件，8 字节；bit28-31 是 R/B 前哨阵地控制状态 */
typedef struct
{
    uint32_t event_data;   // 补给区/能量机关/增益点/前哨控制状态
    uint32_t event_data_2; // 基地阵地/飞镖命中/RMUL 高地等
} ext_event_data_t;

/* 0x0104 裁判警告，3 字节 */
typedef struct
{
    uint8_t level;              // 1 双方黄牌 / 2 黄牌 / 3 红牌 / 4 判负
    uint8_t offending_robot_id; // 违规机器人 ID，判负/双方黄牌为 0
    uint8_t count;              // 对应判罚等级的违规次数
} referee_warning_t;

/* 0x0105 飞镖发射相关，3 字节 */
typedef struct
{
    uint8_t dart_remaining_time; // 己方飞镖发射剩余时间，秒
    uint16_t dart_info;          // 击中目标/被击中次数/选定目标位域
} dart_info_t;

/* 0x0201 机器人性能体系，17 字节 */
typedef struct
{
    uint8_t robot_id;                        // 本机器人 ID
    uint8_t robot_level;                     // 等级
    uint16_t current_HP;                     // 当前血量
    uint16_t maximum_HP;                     // 血量上限
    uint16_t shooter_barrel_cooling_value;   // 射击热量每秒冷却值
    uint16_t shooter_barrel_heat_limit;      // 射击热量上限
    uint16_t chassis_power_limit;            // 底盘功率上限
    float bullet_speed_limit;                // 射击初速度上限
    uint8_t power_management_gimbal_output : 1;  // gimbal 口输出：0 无 / 1 24V
    uint8_t power_management_chassis_output : 1; // chassis 口输出
    uint8_t power_management_shooter_output : 1; // shooter 口输出
} ext_game_robot_state_t;

/* 0x0202 缓冲能量/射击热量，14 字节；电压/电流/功率在 2027 中改为保留位 */
typedef struct
{
    uint16_t reserved1;               // 保留（原 chassis_voltage）
    uint16_t reserved2;               // 保留（原 chassis_current）
    float reserved3;                  // 保留（原 chassis_power）
    uint16_t buffer_energy;           // 缓冲能量，J
    uint16_t shooter_17mm_barrel_heat; // 17mm 发射机构热量
    uint16_t shooter_42mm_barrel_heat; // 42mm 发射机构热量
} ext_power_heat_data_t;

/* 0x0203 机器人位置，12 字节 */
typedef struct
{
    float x;     // x 坐标，m
    float y;     // y 坐标，m
    float angle; // 测速模块朝向，度，正北为 0
} ext_game_robot_pos_t;

/* 0x0204 机器人增益，7 字节 */
typedef struct
{
    uint8_t recovery_buff;      // 回血增益，百分比
    uint16_t cooling_buff;      // 射击热量冷却增益，直接值（2027 为 u16）
    uint8_t defence_buff;       // 防御增益，百分比
    uint8_t vulnerability_buff; // 负防御增益，百分比
    uint16_t attack_buff;       // 攻击增益，百分比（本工程决策唯一必需）
} ext_buff_musk_t;

/* 0x0206 伤害状态，7 字节 */
typedef struct
{
    uint8_t armor_id : 4;            // 装甲/测速模块 ID
    uint8_t HP_deduction_reason : 4; // 扣血原因：0 弹丸 / 1 装甲离线 / 2 超电离线 / 5 撞击
    uint16_t hit_sequence;           // 命中事件序号
    int16_t hit_position_x;          // 命中位置 x，mm
    int16_t hit_position_y;          // 命中位置 y，mm
} ext_robot_hurt_t;

/* 0x0207 实时射击，7 字节 */
typedef struct
{
    uint8_t bullet_type;         // 1 17mm / 2 42mm
    uint8_t shooter_number;      // 1 17mm 发射机构 / 3 42mm 发射机构
    uint8_t launching_frequency; // 射速，Hz
    float initial_speed;         // 初速度，m/s
} ext_shoot_data_t;

/* 0x0208 允许发弹量/金币，8 字节 */
typedef struct
{
    uint16_t projectile_allowance_17mm;    // 17mm 允许发弹量
    uint16_t projectile_allowance_42mm;    // 42mm 允许发弹量
    uint16_t remaining_gold_coin;          // 剩余金币
    uint16_t projectile_allowance_fortress;// 堡垒储备允许发弹量
} projectile_allowance_t;

/* 0x0209 RFID 状态，6 字节 */
typedef struct
{
    uint32_t rfid_status;   // RFID 位掩码
    uint16_t rfid_status_2; // 扩展 RFID 位掩码
} rfid_status_t;

/* 0x020A 飞镖选手端指令，6 字节 */
typedef struct
{
    uint8_t dart_launch_opening_status; // 0 已开启 / 1 关闭 / 2 开启关闭中
    uint8_t reserved;                   // 保留
    uint16_t target_change_time;        // 切换击打目标时的剩余时间，秒
    uint16_t latest_launch_cmd_time;    // 最后一次确定发射指令时的剩余时间，秒
} dart_client_cmd_t;

/* 0x020B 地面机器人位置（哨兵），40 字节，单位 m */
typedef struct
{
    float heavyengineer_x;
    float heavyengineer_y;
    float reserved1;
    float reserved2;
    float standard_3_x;
    float standard_3_y;
    float standard_4_x;
    float standard_4_y;
    float reserved3;
    float reserved4;
} ground_robot_position_t;

/* 0x020C 雷达标记进度，2 字节 */
typedef struct
{
    uint16_t mark_progress; // 标记进度位域
} radar_mark_data_t;

/* 0x020D 哨兵自主决策同步，14 字节 */
typedef struct
{
    uint32_t sentry_info;   // 兑换/复活相关位域
    uint16_t sentry_info_2; // 脱战/姿态/能量机关位域
    uint64_t sentry_info_3; // 各姿态剩余时长
} sentry_info_t;

/* 0x020E 雷达自主决策同步，8 字节 */
typedef struct
{
    uint8_t radar_info;        // 双倍易伤/加密等级/改密钥权限
    uint8_t radar_info_2;      // 装甲加固区域/剩余次数
    uint16_t fortify_center_x; // 加固圆心 x，mm
    uint16_t fortify_center_y; // 加固圆心 y，mm
    uint16_t fortify_radius;   // 加固半径，mm
} radar_info_t;

/* 0x0301 内容头：6 字节 */
typedef struct
{
    uint16_t data_cmd_id; // 子内容 ID
    uint16_t sender_ID;   // 发送者 ID
    uint16_t receiver_ID; // 接收者 ID
} ext_student_interactive_header_data_t;

/* 2027 机器人 ID */
typedef enum
{
    RobotID_RHero = 1,        // 红方重装
    RobotID_RReserved = 2,
    RobotID_RStandard1 = 3,
    RobotID_RStandard2 = 4,
    RobotID_RStandard3 = 5,
    RobotID_RAerial = 6,
    RobotID_RSentry = 7,
    RobotID_RDart = 8,
    RobotID_RRadar = 9,
    RobotID_RBase = 10,
    RobotID_ROutpost = 11,
    RobotID_BHero = 101,
    RobotID_BReserved = 102,
    RobotID_BStandard1 = 103,
    RobotID_BStandard2 = 104,
    RobotID_BStandard3 = 105,
    RobotID_BAerial = 106,
    RobotID_BSentry = 107,
    RobotID_BDart = 108,
    RobotID_BRadar = 109,
    RobotID_BBase = 110,
    RobotID_BOutpost = 111,
} Robot_ID_e;

/* 0x0301 子内容 ID */
typedef enum
{
    UI_Data_ID_Del = 0x100,      // 删除图层
    UI_Data_ID_Draw1 = 0x101,    // 绘一个图形
    UI_Data_ID_Draw2 = 0x102,    // 绘两个图形
    UI_Data_ID_Draw5 = 0x103,    // 绘五个图形
    UI_Data_ID_Draw7 = 0x104,    // 绘七个图形
    UI_Data_ID_DrawChar = 0x110, // 绘字符
    UI_Data_ID_SentryCmd = 0x120,// 哨兵自主决策
    UI_Data_ID_RadarCmd = 0x121, // 雷达自主决策
    Communicate_Data_ID = 0x0200,// 自定义交互数据
} Interactive_Data_ID_e;

/* 交互数据长度 */
typedef enum
{
    Interactive_Data_LEN_Head = 6,
    UI_Operate_LEN_Del = 2,
    UI_Operate_LEN_PerDraw = 15,
    UI_Operate_LEN_DrawChar = 45,
    UI_Operate_LEN_SentryCmd = 4,
    UI_Operate_LEN_RadarCmd = 13,
} Interactive_Data_Length_e;

/* 0x0120 哨兵自主决策 */
typedef struct
{
    uint32_t sentry_cmd; // 复活/兑换/姿态/能量机关位域
} sentry_cmd_t;

/* 0x0121 雷达自主决策 */
typedef struct
{
    uint8_t trigger_double_vulnerability; // 请求双倍易伤，单调递增
    uint8_t key_cmd[7];                   // byte0 类型（1 改密钥 / 2 验证），byte1-6 密钥
    uint8_t use_fortify;                  // 请求装甲加固，单调递增
    uint16_t fortify_center_x;            // 加固圆心 x，mm
    uint16_t fortify_center_y;            // 加固圆心 y，mm
} radar_cmd_t;

/* 自定义交互数据发送内容 */
typedef struct
{
    uint8_t data[Communicate_Data_LEN];
} robot_interactive_data_t;

/* 0x0301 发送帧 */
typedef struct
{
    xFrameHeader FrameHeader;
    uint16_t CmdID;
    ext_student_interactive_header_data_t datahead;
    robot_interactive_data_t Data;
    uint16_t frametail;
} Communicate_SendData_t;

/* 0x0301 接收帧：内容段变长 */
typedef struct
{
    ext_student_interactive_header_data_t datahead;
    uint16_t data_length; // 内容段实际长度（不含 6 字节头）
    uint8_t Data[ROBOT_INTERACTION_DATA_MAX_LEN];
} Communicate_ReceiveData_t;

/* UI 图形数据（15 字节，与 2027 interaction_figure_t 布局一致） */
typedef struct
{
    uint8_t graphic_name[3]; // 图形名
    uint32_t operate_tpye : 3;// 1 增加 / 2 修改 / 3 删除
    uint32_t graphic_tpye : 3;// 0 直线 / 1 矩形 / 2 整圆 / 3 椭圆 / 4 圆弧 / 5 浮点 / 6 整型 / 7 字符
    uint32_t layer : 4;      // 图层 0~9
    uint32_t color : 4;      // 颜色
    uint32_t start_angle : 9;// 起始角度/字号
    uint32_t end_angle : 9;  // 终止角度/小数位
    uint32_t width : 10;     // 线宽
    uint32_t start_x : 11;   // 起点 x
    uint32_t start_y : 11;   // 起点 y
    uint32_t radius : 10;    // 半径/整型低 10 位
    uint32_t end_x : 11;     // 终点 x
    uint32_t end_y : 11;     // 终点 y
} Graph_Data_t;

typedef struct
{
    Graph_Data_t Graph_Control;
    uint8_t show_Data[30];
} String_Data_t;

typedef enum
{
    UI_Data_Del_NoOperate = 0,
    UI_Data_Del_Layer = 1,
    UI_Data_Del_ALL = 2,
} UI_Delete_Operate_e;

typedef enum
{
    UI_Graph_ADD = 1,
    UI_Graph_Change = 2,
    UI_Graph_Del = 3,
} UI_Graph_Operate_e;

typedef enum
{
    UI_Graph_Line = 0,
    UI_Graph_Rectangle = 1,
    UI_Graph_Circle = 2,
    UI_Graph_Ellipse = 3,
    UI_Graph_Arc = 4,
    UI_Graph_Float = 5,
    UI_Graph_Int = 6,
    UI_Graph_Char = 7,
} UI_Graph_Type_e;

typedef enum
{
    UI_Color_Main = 0,
    UI_Color_Yellow = 1,
    UI_Color_Green = 2,
    UI_Color_Orange = 3,
    UI_Color_Purplish_red = 4,
    UI_Color_Pink = 5,
    UI_Color_Cyan = 6,
    UI_Color_Black = 7,
    UI_Color_White = 8,
} UI_Graph_Color_e;

/* 0x0303 小地图指令，12 字节 */
typedef struct
{
    float target_position_x; // 目标 x，m；发送机器人 ID 时为 0
    float target_position_y; // 目标 y，m
    uint8_t cmd_keyboard;    // 键盘通用键值，无按键为 0
    uint8_t target_robot_id; // 对方机器人 ID，发送坐标时为 0
    uint16_t cmd_source;     // 信息来源 ID
} map_command_t;

/* 0x0305 小地图雷达数据，48 字节，单位 cm */
typedef struct
{
    uint16_t opponent_heavyengineer_position_x;
    uint16_t opponent_heavyengineer_position_y;
    uint16_t reserved1;
    uint16_t reserved2;
    uint16_t opponent_infantry_3_position_x;
    uint16_t opponent_infantry_3_position_y;
    uint16_t opponent_infantry_4_position_x;
    uint16_t opponent_infantry_4_position_y;
    uint16_t reserved3;
    uint16_t reserved4;
    uint16_t opponent_sentry_position_x;
    uint16_t opponent_sentry_position_y;
    uint16_t ally_heavy_position_x;
    uint16_t ally_heavy_position_y;
    uint16_t reserved5;
    uint16_t reserved6;
    uint16_t ally_infantry_3_position_x;
    uint16_t ally_infantry_3_position_y;
    uint16_t ally_infantry_4_position_x;
    uint16_t ally_infantry_4_position_y;
    uint16_t reserved7;
    uint16_t reserved8;
    uint16_t ally_sentry_position_x;
    uint16_t ally_sentry_position_y;
} map_robot_data_t;

/* 0x0307 小地图路径，105 字节 */
typedef struct
{
    uint8_t intention;         // 1 攻击 / 2 防守 / 3 移动
    uint16_t start_position_x; // 起点 x，dm
    uint16_t start_position_y; // 起点 y，dm
    int8_t delta_x[49];        // 路径点 x 增量，dm
    int8_t delta_y[49];        // 路径点 y 增量，dm
    uint16_t sender_id;        // 发送者 ID
} map_data_t;

/* 0x0308 小地图自定义消息，34 字节 */
typedef struct
{
    uint16_t sender_id;
    uint16_t receiver_id;
    uint8_t user_data[30]; // UTF-16，支持中文
} custom_info_t;

/* 0x0310 图传链路：机器人→自定义终端，300 字节 */
typedef struct
{
    uint8_t data[LEN_robot_custom_data];
} robot_custom_data_2_t;

/* 0x0311 图传链路：自定义终端→机器人，60 字节 */
typedef struct
{
    uint8_t data[LEN_custom_client_cmd];
} robot_custom_data_t;

/* 0x0A01 雷达：对方位置，24 字节，单位 cm */
typedef struct
{
    uint16_t opponent_heavyengineer_position_x;
    uint16_t opponent_heavyengineer_position_y;
    uint16_t reserved1;
    uint16_t reserved2;
    uint16_t opponent_infantry_3_position_x;
    uint16_t opponent_infantry_3_position_y;
    uint16_t opponent_infantry_4_position_x;
    uint16_t opponent_infantry_4_position_y;
    uint16_t reserved3;
    uint16_t reserved4;
    uint16_t opponent_sentry_position_x;
    uint16_t opponent_sentry_position_y;
} radar_enemy_position_t;

/* 0x0A02 雷达：对方血量，12 字节 */
typedef struct
{
    uint16_t opponent_heavyengineer_HP;
    uint16_t reserved;
    uint16_t opponent_infantry_3_HP;
    uint16_t opponent_infantry_4_HP;
    uint16_t reserved2;
    uint16_t opponent_sentry_HP;
} radar_enemy_hp_t;

/* 0x0A03 雷达：对方发弹量，10 字节 */
typedef struct
{
    uint16_t opponent_heavyengineer_allowance;
    uint16_t opponent_infantry_3_allowance;
    uint16_t opponent_infantry_4_allowance;
    uint16_t reserved;
    uint16_t opponent_sentry_allowance;
} radar_enemy_ammo_t;

/* 0x0A04 雷达：对方宏观状态，12 字节 */
typedef struct
{
    uint16_t opponent_remaining_gold_coin;
    uint16_t opponent_total_gold_coin;
    uint32_t event_data;
    uint32_t event_data_2;
} radar_enemy_macro_t;

/* 单个机器人增益（7 字节，与 0x0204 布局一致） */
typedef struct
{
    uint8_t recovery_buff;
    uint16_t cooling_buff;
    uint8_t defence_buff;
    uint8_t vulnerability_buff;
    uint16_t attack_buff;
} radar_buff_t;

/* 0x0A05 雷达：对方各机器人增益，47 字节 */
typedef struct
{
    radar_buff_t heavyengineer;
    uint8_t reserved1[7];
    radar_buff_t infantry_3;
    radar_buff_t infantry_4;
    radar_buff_t sentry;
    uint8_t sentry_pose;          // 哨兵姿态
    uint8_t heavyengineer_status; // 0 存活 / 1 战亡 / 2 无敌不虚弱 / 3 无敌虚弱
    uint8_t reserved2;
    uint8_t infantry_3_status;
    uint8_t infantry_4_status;
    uint8_t sentry_status;
    uint16_t fortify_center_x;    // 加固圆心 x，mm
    uint16_t fortify_center_y;    // 加固圆心 y，mm
    uint16_t fortify_radius;      // 加固半径，mm
} radar_enemy_buff_t;

/* 0x0A06 雷达：对方干扰波密钥，6 字节 ASCII */
typedef struct
{
    uint8_t key[6];
} radar_enemy_key_t;

#pragma pack()

#endif
