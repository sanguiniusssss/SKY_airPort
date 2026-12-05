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
 */
#ifndef AIRCRAFT_COMM_H
#define AIRCRAFT_COMM_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stdint.h"
#include "bsp_usart.h"
#include "seasky_protocol.h"

#define AIRCRAFT_LINK_CNT         4u
#define AIRCRAFT_LINK_TIMEOUT_MS  3000u
#define AIRCRAFT_RX_BUFF_SIZE     36u
#define AIRCRAFT_TX_BUFF_SIZE     36u
#define AIRCRAFT_MAX_FLOATS       3u

typedef enum
{
    AIR_CMD_DRONE_STATUS   = 0x01,
    AIR_CMD_MISSION_REPORT = 0x02,
    AIR_CMD_MISSION_ACK    = 0x03,
    AIR_CMD_MISSION_ASSIGN = 0x81,
    AIR_CMD_PUSH_OUT       = 0x82,
} AircraftCmdId_e;

typedef enum
{
    AIR_DRONE_ABSENT = 0,
    AIR_DRONE_DOCKED,
    AIR_DRONE_CHARGING,
    AIR_DRONE_READY,
    AIR_DRONE_ARMED,
    AIR_DRONE_FLYING,
    AIR_DRONE_RETURNING,
    AIR_DRONE_FAULT,
    AIR_DRONE_LOST,
} AircraftDroneState_e;

typedef enum
{
    AIR_RESULT_UNFINISHED = 0,
    AIR_RESULT_DONE,
    AIR_RESULT_ABORTED,
} AircraftMissionResult_e;

typedef enum
{
    AIR_TARGET_R = 0,
    AIR_TARGET_B = 1,
} AircraftTargetPos_e;

/* 规则上空中撞击只对中部装甲计分; 上/下仅作为字段保留 */
typedef enum
{
    AIR_PART_TOP = 0,
    AIR_PART_MIDDLE,
    AIR_PART_BOTTOM,
} AircraftTargetPart_e;

typedef enum
{
    AIR_ABORT_NONE = 0,
    AIR_ABORT_TARGET_DEAD,
    AIR_ABORT_TARGET_FRIENDLY,
    AIR_ABORT_ROTATION_UNSUITABLE,
    AIR_ABORT_VISION_LOST,
    AIR_ABORT_BATTERY_LOW,
    AIR_ABORT_TIMEOUT,
    AIR_ABORT_GEOFENCE,
    AIR_ABORT_COLLISION_RISK,
    AIR_ABORT_OTHER,
} AircraftAbortReason_e;

typedef struct
{
    uint8_t drone_id;
    uint8_t state;
    uint8_t battery_pct;
    uint16_t battery_mv;
    uint16_t mission_id;
} Aircraft_DroneStatus_s;

typedef struct
{
    uint8_t drone_id;
    uint16_t mission_id;
    uint8_t result;
    uint8_t hits_done;
    uint8_t abort_reason;
    uint8_t battery_end_pct;
} Aircraft_MissionReport_s;

typedef struct
{
    uint8_t drone_id;
    uint16_t mission_id;
    uint8_t accepted;
    uint8_t reason;
} Aircraft_MissionAck_s;

typedef struct
{
    uint16_t mission_id;
    uint8_t drone_id;
    uint8_t target_pos;
    uint8_t target_part;
    uint8_t hit_count;
} Aircraft_MissionAssign_s;

typedef struct
{
    uint16_t mission_id;
    uint8_t will_push_out;
} Aircraft_PushOutCmd_s;

typedef struct AircraftLink AircraftLink;

typedef struct
{
    UART_HandleTypeDef *usart_handle;
    uint8_t drone_id;

    void (*on_drone_status)(AircraftLink *, const Aircraft_DroneStatus_s *);
    void (*on_mission_report)(AircraftLink *, const Aircraft_MissionReport_s *);
    void (*on_mission_ack)(AircraftLink *, const Aircraft_MissionAck_s *);
    void (*on_link_change)(AircraftLink *, uint8_t online);
} AircraftComm_Config_s;

typedef struct
{
    uint32_t rx_ok;
    uint32_t parse_fail;
} AircraftLinkStats_s;

/** @brief 注册一条链路(按调用顺序对应内部下标); 失败返回 NULL */
AircraftLink *AircraftCommRegister(const AircraftComm_Config_s *cfg);

/** @brief 下发任务; 0=成功, 1=参数错误/串口忙 */
uint8_t AircraftCommSendMissionAssign(AircraftLink *link, const Aircraft_MissionAssign_s *msg);

/** @brief 推出机库指令; 0=成功, 1=参数错误/串口忙 */
uint8_t AircraftCommSendPushOut(AircraftLink *link, const Aircraft_PushOutCmd_s *msg);

/** @brief 链路在线检测(3s 无合法帧判离线), 建议 200Hz 调用 */
void AircraftCommTask(void);

/** @brief 读取统计 */
void AircraftCommGetStats(const AircraftLink *link, AircraftLinkStats_s *out);

#ifdef __cplusplus
}
#endif

#endif /* AIRCRAFT_COMM_H */
