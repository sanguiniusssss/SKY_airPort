/**
 * @file aircraft_comm.h
 * @brief 机场<->无人机 链路层: 4 条 UART 的可靠收发(停等 ACK/重传/去重/在线状态).
 *        HAL 只经 bsp_usart; 本模块不直接调用 HAL.
 */
#ifndef AIRCRAFT_COMM_H
#define AIRCRAFT_COMM_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stdint.h"
#include "bsp_usart.h"
#include "aircraft_protocol.h"

#define AIRCRAFT_LINK_CNT        4u
#define AIRCRAFT_RX_RING_SIZE    512u
#define AIRCRAFT_TX_QUEUE_DEPTH  8u
#define AIRCRAFT_ACK_TIMEOUT_MS  100u
#define AIRCRAFT_MAX_RETRIES     3u
#define AIRCRAFT_LINK_TIMEOUT_MS 3000u
#define AIRCRAFT_RX_BUFF_SIZE    128u

typedef struct AircraftLink AircraftLink;

typedef struct
{
    UART_HandleTypeDef *usart_handle;
    uint8_t drone_id;

    void (*on_drone_status)(AircraftLink *, const Aircraft_DroneStatus_s *);
    void (*on_mission_report)(AircraftLink *, const Aircraft_MissionReport_s *);
    void (*on_mission_ack)(AircraftLink *, const Aircraft_MissionAck_s *);
    void (*on_tx_fail)(AircraftLink *, uint8_t type, uint16_t seq, uint8_t reason);
    void (*on_link_change)(AircraftLink *, uint8_t online);
} AircraftComm_Config_s;

typedef struct
{
    uint32_t rx_ok, crc_err, frame_err, ack_timeout, tx_fail, retransmit, rx_overrun;
} AircraftLinkStats_s;

/** @brief 注册一条链路(按调用顺序对应内部下标); 失败返回 NULL */
AircraftLink *AircraftCommRegister(const AircraftComm_Config_s *cfg);

/** @brief 入队一帧业务数据(payload 为 packed 结构体); 0=成功, 1=参数错误/队列满 */
uint8_t AircraftCommSend(AircraftLink *link, uint8_t type, const void *payload, uint16_t len);

/** @brief 链路层周期任务, 建议 200Hz 调用 */
void AircraftCommTask(void);

/** @brief 读取统计 */
void AircraftCommGetStats(const AircraftLink *link, AircraftLinkStats_s *out);

#ifdef __cplusplus
}
#endif

#endif /* AIRCRAFT_COMM_H */
