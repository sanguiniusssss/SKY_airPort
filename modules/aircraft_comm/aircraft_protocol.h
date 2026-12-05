/**
 * @file aircraft_protocol.h
 * @brief 机场<->无人机 串口协议: 常量/枚举/消息结构体/CRC16/编解码/流式解析.
 *        纯协议层: 不依赖 HAL/RTOS, 可在主机侧单测.
 */
#ifndef AIRCRAFT_PROTOCOL_H
#define AIRCRAFT_PROTOCOL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#define AIR_FRAME_SOF        0xA5u
#define AIR_PROTOCOL_VERSION 0x01u
#define AIR_HEADER_LEN       7u
#define AIR_CRC_LEN          2u
#define AIR_MAX_PAYLOAD      96u
#define AIR_MAX_FRAME        (AIR_HEADER_LEN + AIR_MAX_PAYLOAD + AIR_CRC_LEN)

typedef enum
{
    AIR_MSG_ACK            = 0x00,
    AIR_MSG_DRONE_STATUS   = 0x01,
    AIR_MSG_MISSION_REPORT = 0x02,
    AIR_MSG_MISSION_ACK    = 0x03,
    AIR_MSG_MISSION_ASSIGN = 0x81,
    AIR_MSG_PUSH_OUT       = 0x82,
} AircraftMsgType_e;

/* 与规范 DroneState 对齐 */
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

typedef enum
{
    AIR_ACK_OK = 0,
    AIR_ACK_REJECT = 1,
} AircraftAckResult_e;

typedef enum
{
    AIR_PARSE_ERR_VERSION = 0,
    AIR_PARSE_ERR_LENGTH,
    AIR_PARSE_ERR_CRC,
} AircraftParseError_e;

#pragma pack(push, 1)

/* 0x01 机->库: 停靠/充电时 1Hz */
typedef struct
{
    uint8_t  drone_id;
    uint8_t  state;        /* AircraftDroneState_e */
    uint8_t  battery_pct;  /* 0..100 */
    uint16_t battery_mv;
    uint16_t mission_id;
} Aircraft_DroneStatus_s;

/* 0x02 机->库: 上一个任务结果 */
typedef struct
{
    uint8_t  drone_id;
    uint16_t mission_id;
    uint8_t  result;        /* AircraftMissionResult_e */
    uint8_t  hits_done;     /* 0..2 */
    uint8_t  abort_reason;  /* AircraftAbortReason_e */
    uint8_t  battery_end_pct;
} Aircraft_MissionReport_s;

/* 0x03 机->库: 收到 MissionAssign 后 */
typedef struct
{
    uint8_t  drone_id;
    uint16_t mission_id;
    uint8_t  accepted;      /* 1 接受 / 0 拒绝 */
    uint8_t  reason;        /* 0 OK / 1 BUSY / 2 LOW_BATTERY / 3 FAULT / 4 BAD_VERSION / 9 OTHER */
} Aircraft_MissionAck_s;

/* 0x81 库->机: 起飞前下发 */
typedef struct
{
    uint16_t mission_id;
    uint8_t  drone_id;
    uint8_t  target_pos;    /* AircraftTargetPos_e */
    uint8_t  target_part;   /* AircraftTargetPart_e */
    uint8_t  hit_count;     /* 1..2 */
} Aircraft_MissionAssign_s;

/* 0x82 库->机: 是否推出机库 */
typedef struct
{
    uint16_t mission_id;
    uint8_t  will_push_out; /* 1 推出 / 0 不推出 */
} Aircraft_PushOutCmd_s;

/* 0x00 通用 ACK */
typedef struct
{
    uint8_t  acked_type;
    uint16_t acked_seq;
    uint8_t  result;        /* AircraftAckResult_e */
    uint8_t  reason;
} Aircraft_Ack_s;

#pragma pack(pop)

_Static_assert(sizeof(Aircraft_DroneStatus_s) == 7, "DroneStatus must be 7 bytes");
_Static_assert(sizeof(Aircraft_MissionReport_s) == 7, "MissionReport must be 7 bytes");
_Static_assert(sizeof(Aircraft_MissionAck_s) == 5, "MissionAck must be 5 bytes");
_Static_assert(sizeof(Aircraft_MissionAssign_s) == 6, "MissionAssign must be 6 bytes");
_Static_assert(sizeof(Aircraft_PushOutCmd_s) == 3, "PushOutCmd must be 3 bytes");
_Static_assert(sizeof(Aircraft_Ack_s) == 5, "Ack must be 5 bytes");

/** @brief CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, 不反射, xorout 0 */
uint16_t AircraftCrc16(const uint8_t *data, uint16_t len);

/** @brief 编码一帧; 返回整帧长度, 参数非法返回 0 */
uint16_t AircraftProtocolEncode(uint8_t *out, uint8_t type, uint16_t seq,
                                const void *payload, uint16_t len);

typedef void (*AircraftFrameCallback_t)(void *ctx, uint8_t type, uint16_t seq,
                                        const uint8_t *payload, uint16_t len);
typedef void (*AircraftParserErrorCallback_t)(void *ctx, uint8_t reason);

typedef struct
{
    uint8_t  buf[AIR_MAX_FRAME];
    uint16_t idx;
    AircraftFrameCallback_t cb;
    void *ctx;
    AircraftParserErrorCallback_t on_error;
    void *err_ctx;
} AircraftFrameParser_t;

void AircraftParserInit(AircraftFrameParser_t *p, AircraftFrameCallback_t cb, void *ctx);
void AircraftParserSetErrorCallback(AircraftFrameParser_t *p, AircraftParserErrorCallback_t on_error, void *ctx);
void AircraftParserFeedByte(AircraftFrameParser_t *p, uint8_t byte);
void AircraftParserFeed(AircraftFrameParser_t *p, const uint8_t *data, uint16_t len);

#ifdef __cplusplus
}
#endif

#endif /* AIRCRAFT_PROTOCOL_H */
