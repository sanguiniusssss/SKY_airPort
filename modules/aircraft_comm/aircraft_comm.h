/**
 * @file aircraft_comm.h
 * @brief 机场<->无人机 链路层: 复用框架视觉/上位机协议(seasky_protocol)的帧格式与CRC.
 *
 * 帧: A5 | data_length(u16 LE) | CRC8 | cmd_id(u16 LE) | flags(u16 LE) | float... | CRC16
 *     - data_length = 4*N + 2 (flags 计入 data)
 *     - CRC8: SHT75 表/init 0x00, 覆盖前 3 字节
 *     - CRC16: Modbus(0xA001)/init 0xFFFF, 覆盖除末尾 2 字节
 *     - 无 seq/ACK/重传 (与视觉协议一致)
 *
 * 消息内容映射 (cmd_id + flags + float[]):
 *   0x01 DroneStatus   机->库: flags=(state<<8)|drone_id, float[battery_pct, battery_mv, mission_id]
 *   0x02 MissionReport 机->库: flags=(result<<8)|hits_done, float[mission_id, abort_reason, battery_end_pct]
 *   0x03 MissionAck    机->库: flags=(accepted<<8)|reason, float[mission_id]
 *   0x81 MissionAssign 库->机: flags=(drone_id<<8)|(hit_count<<4)|(target_part<<1)|target_pos,
 *                              float[mission_id]
 *   0x82 PushOutCmd    库->机: flags=will_push_out, float[mission_id]
 *
 * 用法: AircraftCommRegister -> AircraftCommSend; 任务里用 AircraftCommGet* 轮询回包.
 */
#ifndef AIRCRAFT_COMM_H
#define AIRCRAFT_COMM_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stdint.h"
#include "bsp_usart.h"
#include "seasky_protocol.h"

#define AIRCRAFT_LINK_CNT 4u /* 最多同时管理的飞机链路数(4 路) */

typedef enum
{
    AIR_CMD_DRONE_STATUS   = 0x01, /* 上行 机->库: 周期性上报飞机状态(电量/飞行阶段) */
    AIR_CMD_MISSION_REPORT = 0x02, /* 上行 机->库: 任务结束后的结果汇报(完成/中止+原因) */
    AIR_CMD_MISSION_ACK    = 0x03, /* 上行 机->库: 对下发任务的接受/拒绝应答 */
    AIR_CMD_MISSION_ASSIGN = 0x81, /* 下行 库->机: 向指定飞机下发任务(目标/部位/命中数) */
    AIR_CMD_PUSH_OUT       = 0x82, /* 下行 库->机: 放行指令(命令无人机推出机库起飞) */
} AircraftCmdId_e;

typedef enum
{
    AIR_DRONE_ABSENT = 0,   /* 不在机库/未被识别 */
    AIR_DRONE_DOCKED,       /* 已停泊入坞 */
    AIR_DRONE_CHARGING,     /* 充电中 */
    AIR_DRONE_READY,        /* 就绪: 可接收任务 */
    AIR_DRONE_ARMED,        /* 已解锁上电待命 */
    AIR_DRONE_FLYING,       /* 起飞飞行中 */
    AIR_DRONE_RETURNING,    /* 任务结束返航中 */
    AIR_DRONE_FAULT,        /* 自身故障 */
    AIR_DRONE_LOST,         /* 失联(超时无状态帧) */
} AircraftDroneState_e;

typedef enum
{
    AIR_RESULT_UNFINISHED = 0, /* 任务未完成(进行中或未出结果) */
    AIR_RESULT_DONE,           /* 任务完成 */
} AircraftMissionResult_e;

typedef enum
{
    AIR_TARGET_R = 0, /* 目标=红色方(装甲) */
    AIR_TARGET_B = 1, /* 目标=蓝色方(装甲) */
} AircraftTargetPos_e;

/* 规则上空中撞击只对中部装甲计分; 上/下仅作为字段保留 */
typedef enum
{
    AIR_PART_TOP = 0,    /* 上装甲(字段保留, 空中撞击不计分) */
    AIR_PART_MIDDLE,     /* 中装甲(唯一计分部位) */
    AIR_PART_BOTTOM,     /* 下装甲(字段保留) */
} AircraftTargetPart_e;

/* 机场侧统一的"消息视图": cmd_id 区分类型, 只填该类型用到的字段, 其余为 0. */
typedef struct
{
    uint8_t  cmd_id;       /* 消息类型标识(AircraftCmdId_e), 决定下边哪些字段有效 */
    uint8_t  drone_id;     /* 飞机编号(1~15): 上行由链路自动回填, 下行指定目标机 */
    uint16_t mission_id;   /* 任务编号: 所有消息共用, 用于任务配对追踪 */

    /* DroneStatus (0x01) 机->库 定期状态心脏 */
    uint16_t battery_mv;    /* 电池电压 mV */

    /* MissionReport (0x02) 机->库 任务结果 */
    uint8_t  result;         /* 任务结果(AircraftMissionResult_e) */

    /* MissionAssign (0x81) 库->机 下发任务 */
    uint8_t  target_pos;   /* 目标方(AircraftTargetPos_e R/B) */
    uint8_t  target_part;  /* 撞击部位(AircraftTargetPart_e) */
    uint8_t  hit_count;    /* 要求命中数(2bit, 0~3) */

    /* PushOutCmd (0x82) 库->机 放行 */
    uint8_t  will_push_out; /* 1=命令推出机库起飞 0=不放行 */
} AircraftMessage_s;

typedef struct AircraftLinkInstance AircraftLinkInstance; /* 前向声明: 链路实例实体定义在 .c 内部 */

typedef struct
{
    uint32_t rx_ok_cnt;      /* 成功解析的帧数 */
    uint32_t parse_fail_cnt; /* 解析失败次数 */
} AircraftLinkStats_s;

/** @brief 注册一条链路(按调用顺序对应内部下标); 失败返回 NULL */
AircraftLinkInstance *AircraftCommRegister(UART_HandleTypeDef *usart_handle, uint8_t drone_id);

/** @brief 发送 0x81 MissionAssign 或 0x82 PushOutCmd; 0=成功, 1=参数错误/串口忙 */
uint8_t AircraftCommSend(AircraftLinkInstance *link_instance, const AircraftMessage_s *message);

/** @brief 取最新回包; 返回 1=有新数据(同时清标志), 0=无 */
uint8_t AircraftCommGetStatus(AircraftLinkInstance *link_instance, AircraftMessage_s *out_message);
uint8_t AircraftCommGetReport(AircraftLinkInstance *link_instance, AircraftMessage_s *out_message);
uint8_t AircraftCommGetMissionAck(AircraftLinkInstance *link_instance, AircraftMessage_s *out_message);

/** @brief 链路是否在线(3s 内有合法帧) */
uint8_t AircraftCommIsOnline(const AircraftLinkInstance *link_instance);

/** @brief 读取统计 */
void AircraftCommGetStats(const AircraftLinkInstance *link_instance, AircraftLinkStats_s *out_stats);

#ifdef __cplusplus
}
#endif

#endif /* AIRCRAFT_COMM_H */