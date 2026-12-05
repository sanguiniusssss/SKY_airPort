/**
 * @file aircraft_comm.c
 * @brief 链路层实现: 注册/接收环形缓冲/流式解析/在线状态/停等发送/ACK/重传/去重.
 *        中断回调只做拷贝; 解析、发送与超时在 AircraftCommTask() 中完成.
 */
#include "aircraft_comm.h"

#include <string.h>

#include "cmsis_os.h"

struct AircraftLink
{
    USARTInstance *usart;
    AircraftComm_Config_s cfg;
    AircraftFrameParser_t parser;

    uint8_t rx_ring[AIRCRAFT_RX_RING_SIZE];
    volatile uint16_t rx_head;
    volatile uint16_t rx_tail;

    struct
    {
        uint8_t frame[AIR_MAX_FRAME];
        uint16_t len;
        uint8_t type;
        uint16_t seq;
        uint8_t retries;
        uint8_t inflight_sent;
        uint32_t deadline_ms;
    } tx_queue[AIRCRAFT_TX_QUEUE_DEPTH];
    uint8_t tx_head;
    uint8_t tx_tail;
    uint8_t tx_count;
    uint32_t tx_free_at_ms;

    struct
    {
        uint8_t frame[16];
        uint16_t len;
    } ack_queue[4];
    uint8_t ack_head;
    uint8_t ack_tail;
    uint8_t ack_count;

    uint16_t tx_seq;
    uint16_t last_rx_seq;
    uint8_t have_last_rx;
    uint32_t last_rx_ms;
    uint8_t online;
    AircraftLinkStats_s stats;
};

static AircraftLink g_links[AIRCRAFT_LINK_CNT];
static uint8_t g_link_count;

static void link_capture(AircraftLink *link);
static void tx_tick(AircraftLink *link, uint32_t now);

static void rx_cb_0(void) { link_capture(&g_links[0]); }
static void rx_cb_1(void) { link_capture(&g_links[1]); }
static void rx_cb_2(void) { link_capture(&g_links[2]); }
static void rx_cb_3(void) { link_capture(&g_links[3]); }

static usart_module_callback rx_cb_table[AIRCRAFT_LINK_CNT] = {rx_cb_0, rx_cb_1, rx_cb_2, rx_cb_3};

/* ---------------- 环形缓冲 ---------------- */

static void ring_push(AircraftLink *link, uint8_t byte)
{
    uint16_t next = (uint16_t)((link->rx_head + 1u) % AIRCRAFT_RX_RING_SIZE);
    if (next == link->rx_tail)
    {
        link->stats.rx_overrun++;
        return;
    }
    link->rx_ring[link->rx_head] = byte;
    link->rx_head = next;
}

static uint8_t ring_pop(AircraftLink *link, uint8_t *byte)
{
    if (link->rx_tail == link->rx_head)
        return 0;
    *byte = link->rx_ring[link->rx_tail];
    link->rx_tail = (uint16_t)((link->rx_tail + 1u) % AIRCRAFT_RX_RING_SIZE);
    return 1;
}

/* 中断上下文: 只拷贝, 不解析/不打印 */
static void link_capture(AircraftLink *link)
{
    if (link == NULL || link->usart == NULL)
        return;

    uint16_t n = link->usart->last_recv_len;
    for (uint16_t i = 0; i < n; i++)
        ring_push(link, link->usart->recv_buff[i]);
}

/* ---------------- 发送队列 ---------------- */

static uint32_t frame_time_ms(uint16_t len)
{
    return (uint32_t)(((uint32_t)len * 10u * 1000u) / 115200u) + 1u;
}

static void tx_dequeue(AircraftLink *link)
{
    if (link->tx_count == 0)
        return;
    link->tx_head = (uint8_t)((link->tx_head + 1u) % AIRCRAFT_TX_QUEUE_DEPTH);
    link->tx_count--;
}

static void tx_tick(AircraftLink *link, uint32_t now)
{
    if (link->usart == NULL)
        return;
    if ((int32_t)(now - link->tx_free_at_ms) < 0)
        return;

    /* ACK 优先, 使用独立缓冲, 不影响在途数据帧 */
    if (link->ack_count > 0)
    {
        uint8_t idx = link->ack_head;
        USARTSend(link->usart, link->ack_queue[idx].frame, link->ack_queue[idx].len, USART_TRANSFER_DMA);
        link->tx_free_at_ms = now + frame_time_ms(link->ack_queue[idx].len);
        link->ack_head = (uint8_t)((link->ack_head + 1u) % 4u);
        link->ack_count--;
        return;
    }

    if (link->tx_count == 0)
        return;

    uint8_t head = link->tx_head;

    if (!link->tx_queue[head].inflight_sent)
    {
        USARTSend(link->usart, link->tx_queue[head].frame, link->tx_queue[head].len, USART_TRANSFER_DMA);
        link->tx_queue[head].inflight_sent = 1;
        link->tx_queue[head].deadline_ms = now + AIRCRAFT_ACK_TIMEOUT_MS;
        link->tx_free_at_ms = now + frame_time_ms(link->tx_queue[head].len);
        return;
    }

    if ((int32_t)(now - link->tx_queue[head].deadline_ms) < 0)
        return;

    if (link->tx_queue[head].retries < AIRCRAFT_MAX_RETRIES)
    {
        /* 重传必须沿用同一 seq 与同一 frame[] */
        USARTSend(link->usart, link->tx_queue[head].frame, link->tx_queue[head].len, USART_TRANSFER_DMA);
        link->tx_queue[head].retries++;
        link->stats.retransmit++;
        link->tx_queue[head].deadline_ms = now + AIRCRAFT_ACK_TIMEOUT_MS;
        link->tx_free_at_ms = now + frame_time_ms(link->tx_queue[head].len);
        return;
    }

    link->stats.tx_fail++;
    link->stats.ack_timeout++;
    if (link->cfg.on_tx_fail)
        link->cfg.on_tx_fail(link, link->tx_queue[head].type, link->tx_queue[head].seq, 0);
    tx_dequeue(link);
}

uint8_t AircraftCommSend(AircraftLink *link, uint8_t type, const void *payload, uint16_t len)
{
    if (link == NULL || len > AIR_MAX_PAYLOAD)
        return 1;
    if (link->tx_count >= AIRCRAFT_TX_QUEUE_DEPTH)
        return 1;

    uint8_t slot = link->tx_tail;
    uint16_t seq = link->tx_seq;

    uint16_t flen = AircraftProtocolEncode(link->tx_queue[slot].frame, type, seq, payload, len);
    if (flen == 0)
        return 1;

    link->tx_queue[slot].len = flen;
    link->tx_queue[slot].type = type;
    link->tx_queue[slot].seq = seq;
    link->tx_queue[slot].retries = 0;
    link->tx_queue[slot].inflight_sent = 0;
    link->tx_queue[slot].deadline_ms = 0;

    link->tx_seq++;
    link->tx_tail = (uint8_t)((link->tx_tail + 1u) % AIRCRAFT_TX_QUEUE_DEPTH);
    link->tx_count++;
    return 0;
}

/* ---------------- 接收分发 ---------------- */

static uint16_t payload_size_of(uint8_t type)
{
    switch (type)
    {
    case AIR_MSG_ACK:            return (uint16_t)sizeof(Aircraft_Ack_s);
    case AIR_MSG_DRONE_STATUS:   return (uint16_t)sizeof(Aircraft_DroneStatus_s);
    case AIR_MSG_MISSION_REPORT: return (uint16_t)sizeof(Aircraft_MissionReport_s);
    case AIR_MSG_MISSION_ACK:    return (uint16_t)sizeof(Aircraft_MissionAck_s);
    case AIR_MSG_MISSION_ASSIGN: return (uint16_t)sizeof(Aircraft_MissionAssign_s);
    case AIR_MSG_PUSH_OUT:       return (uint16_t)sizeof(Aircraft_PushOutCmd_s);
    default:                     return 0xFFFFu;
    }
}

static void ack_enqueue(AircraftLink *link, uint8_t acked_type, uint16_t acked_seq,
                        uint8_t result, uint8_t reason)
{
    Aircraft_Ack_s ack = {0};
    ack.acked_type = acked_type;
    ack.acked_seq = acked_seq;
    ack.result = result;
    ack.reason = reason;

    if (link->ack_count >= 4u)
    { /* 覆盖最旧项, 避免 ACK 丢失导致对端无限重传 */
        link->ack_head = (uint8_t)((link->ack_head + 1u) % 4u);
        link->ack_count--;
    }

    uint8_t slot = link->ack_tail;
    uint16_t flen = AircraftProtocolEncode(link->ack_queue[slot].frame, AIR_MSG_ACK, acked_seq,
                                           &ack, (uint16_t)sizeof(ack));
    if (flen == 0)
        return;

    link->ack_queue[slot].len = flen;
    link->ack_tail = (uint8_t)((link->ack_tail + 1u) % 4u);
    link->ack_count++;
}

static void on_parse_error(void *ctx, uint8_t reason)
{
    AircraftLink *link = (AircraftLink *)ctx;
    if (link == NULL)
        return;
    if (reason == AIR_PARSE_ERR_CRC)
        link->stats.crc_err++;
    else
        link->stats.frame_err++;
}

static void on_frame(void *ctx, uint8_t type, uint16_t seq, const uint8_t *payload, uint16_t len)
{
    AircraftLink *link = (AircraftLink *)ctx;
    if (link == NULL)
        return;

    /* CRC 合法的帧即视为链路存活 */
    link->last_rx_ms = osKernelSysTick();
    if (!link->online)
    {
        link->online = 1;
        if (link->cfg.on_link_change)
            link->cfg.on_link_change(link, 1);
    }

    if (type == AIR_MSG_ACK)
    {
        if (len != sizeof(Aircraft_Ack_s))
        {
            link->stats.frame_err++;
            return;
        }
        Aircraft_Ack_s ack;
        memcpy(&ack, payload, sizeof(ack));

        if (link->tx_count == 0)
            return; /* 迟到的 ACK */
        uint8_t head = link->tx_head;
        if (ack.acked_type != link->tx_queue[head].type || ack.acked_seq != link->tx_queue[head].seq)
            return; /* 与在途帧不匹配 */

        link->stats.rx_ok++;
        if (ack.result == AIR_ACK_OK)
        {
            tx_dequeue(link);
        }
        else
        {
            link->stats.tx_fail++;
            if (link->cfg.on_tx_fail)
                link->cfg.on_tx_fail(link, link->tx_queue[head].type, link->tx_queue[head].seq, ack.reason);
            tx_dequeue(link);
        }
        return;
    }

    uint16_t expect = payload_size_of(type);
    if (expect == 0xFFFFu || expect != len)
    {
        link->stats.frame_err++;
        ack_enqueue(link, type, seq, AIR_ACK_REJECT, 4);
        return;
    }

    /* 对端因 ACK 丢失而重传同一 seq: 只回 ACK, 不重复交付 */
    if (link->have_last_rx && seq == link->last_rx_seq)
    {
        ack_enqueue(link, type, seq, AIR_ACK_OK, 0);
        return;
    }

    link->last_rx_seq = seq;
    link->have_last_rx = 1;
    link->stats.rx_ok++;

    switch (type)
    {
    case AIR_MSG_DRONE_STATUS:
    {
        Aircraft_DroneStatus_s msg;
        memcpy(&msg, payload, sizeof(msg));
        if (link->cfg.on_drone_status)
            link->cfg.on_drone_status(link, &msg);
        break;
    }
    case AIR_MSG_MISSION_REPORT:
    {
        Aircraft_MissionReport_s msg;
        memcpy(&msg, payload, sizeof(msg));
        if (link->cfg.on_mission_report)
            link->cfg.on_mission_report(link, &msg);
        break;
    }
    case AIR_MSG_MISSION_ACK:
    {
        Aircraft_MissionAck_s msg;
        memcpy(&msg, payload, sizeof(msg));
        if (link->cfg.on_mission_ack)
            link->cfg.on_mission_ack(link, &msg);
        break;
    }
    default:
        break;
    }

    ack_enqueue(link, type, seq, AIR_ACK_OK, 0);
}

AircraftLink *AircraftCommRegister(const AircraftComm_Config_s *cfg)
{
    if (cfg == NULL || cfg->usart_handle == NULL || g_link_count >= AIRCRAFT_LINK_CNT)
        return NULL;

    uint8_t idx = g_link_count;
    AircraftLink *link = &g_links[idx];
    memset(link, 0, sizeof(*link));
    link->cfg = *cfg;
    AircraftParserInit(&link->parser, on_frame, link);
    AircraftParserSetErrorCallback(&link->parser, on_parse_error, link);

    USART_Init_Config_s u = {
        .recv_buff_size = AIRCRAFT_RX_BUFF_SIZE,
        .Init_Choice = USART_INIT_NORMAL,
        .usart_handle = cfg->usart_handle,
        .module_callback = rx_cb_table[idx],
    };
    link->usart = USARTRegister(&u);
    if (link->usart == NULL)
        return NULL;

    g_link_count++;
    return link;
}

void AircraftCommTask(void)
{
    uint32_t now = osKernelSysTick();

    for (uint8_t i = 0; i < g_link_count; i++)
    {
        AircraftLink *link = &g_links[i];

        uint8_t byte;
        while (ring_pop(link, &byte))
            AircraftParserFeedByte(&link->parser, byte);

        tx_tick(link, now);

        if (link->online && (uint32_t)(now - link->last_rx_ms) > AIRCRAFT_LINK_TIMEOUT_MS)
        {
            link->online = 0;

            link->tx_head = 0;
            link->tx_tail = 0;
            link->tx_count = 0;
            link->tx_free_at_ms = 0;
            for (uint8_t k = 0; k < AIRCRAFT_TX_QUEUE_DEPTH; k++)
            {
                link->tx_queue[k].inflight_sent = 0;
                link->tx_queue[k].retries = 0;
            }
            link->ack_head = 0;
            link->ack_tail = 0;
            link->ack_count = 0;

            /* 链路恢复后允许首帧重新交付 */
            link->have_last_rx = 0;

            if (link->cfg.on_link_change)
                link->cfg.on_link_change(link, 0);
        }
    }
}

void AircraftCommGetStats(const AircraftLink *link, AircraftLinkStats_s *out)
{
    if (link == NULL || out == NULL)
        return;
    *out = link->stats;
}
