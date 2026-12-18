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
 * 统一数据包(双向同格式, 每次通信都带全部字段; 只有电压会实时变化):
 *   cmd_id = 0x10, flags = 0 (保留)
 *   float[0] drone_id     飞机编号 1~4
 *   float[1] mission_id   任务编号 (0 = 无任务)
 *   float[2] battery_mv   电池电压 mV (机->库有效, 库->机填 0)
 *   float[3] result       任务结果 0=未完成 1=完成 (机->库有效)
 *   float[4] target_pos   目标方 0=R 1=B          (库->机有效)
 *   float[5] target_part  撞击部位 0=上 1=中 2=下 (库->机有效)
 *   float[6] hit_count    要求命中数              (库->机有效)
 *
 * 通信时机: 飞机被拉回机库后才与机场通信, 周期性发送整包
 *          (电压实时刷新, 其余字段保持当前值); 机场只管下发下一次任务,
 *          不等飞机确认, 也不处理拒绝.
 * 用法: AircraftCommRegister -> AircraftCommSend; 任务里用 AircraftCommGetMessage 轮询.
 */
#ifndef AIRCRAFT_COMM_H
#define AIRCRAFT_COMM_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stdint.h"
#include "bsp_usart.h"
#include "seasky_protocol.h"

#define AIRCRAFT_LINK_CNT    4u    /* 最多同时管理的飞机链路数(4 路) */
#define AIRCRAFT_CMD_STATE   0x10u /* 统一数据包的 cmd_id(双向相同) */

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

/* 统一数据包. 机->库: 电压/结果有效; 库->机: 目标/部位/命中数有效. */
typedef struct
{
    uint8_t  drone_id;    /* 飞机编号 1~4 (上行由链路自动回填, 下行指定目标机) */
    uint16_t mission_id;  /* 任务编号: 0=无任务; 用于配对"这个结果属于哪次任务" */
    uint16_t battery_mv;  /* 电池电压 mV (飞机只能测电压, 百分比由机场换算) */
    uint8_t  result;      /* 任务结果(AircraftMissionResult_e) */
    uint8_t  target_pos;  /* 目标方(AircraftTargetPos_e R/B) */
    uint8_t  target_part; /* 撞击部位(AircraftTargetPart_e) */
    uint8_t  hit_count;   /* 要求命中数(0~3) */
} AircraftMessage_s;

typedef struct AircraftLinkInstance AircraftLinkInstance; /* 前向声明: 链路实例实体定义在 .c 内部 */

/** @brief 注册一条链路(按调用顺序对应内部下标); 失败返回 NULL */
AircraftLinkInstance *AircraftCommRegister(UART_HandleTypeDef *usart_handle, uint8_t drone_id);

/** @brief 发送统一数据包(下行任务/清空); 0=成功, 1=参数错误/串口忙 */
uint8_t AircraftCommSend(AircraftLinkInstance *link_instance, const AircraftMessage_s *message);

/** @brief 取最新收到的数据包; 返回 1=有新数据(同时清标志), 0=无 */
uint8_t AircraftCommGetMessage(AircraftLinkInstance *link_instance, AircraftMessage_s *out_message);

#ifdef __cplusplus
}
#endif

#endif /* AIRCRAFT_COMM_H */
