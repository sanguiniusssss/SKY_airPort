/**
 * @file aircraft_comm.c
 * @brief 链路层实现: 注册/接收环形缓冲/流式解析/在线状态/统计.
 *        中断回调只做拷贝; 解析与超时在 AircraftCommTask() 中完成.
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

    /* TX 字段由 Task 3 使用, 此处先定义 */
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

static void rx_cb_0(void) { link_capture(&g_links[0]); }
static void rx_cb_1(void) { link_capture(&g_links[1]); }
static void rx_cb_2(void) { link_capture(&g_links[2]); }
static void rx_cb_3(void) { link_capture(&g_links[3]); }

static usart_module_callback rx_cb_table[AIRCRAFT_LINK_CNT] = {rx_cb_0, rx_cb_1, rx_cb_2, rx_cb_3};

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

    uint16_t expect = payload_size_of(type);
    if (expect == 0xFFFFu || expect != len)
    {
        link->stats.frame_err++;
        return;
    }

    link->stats.rx_ok++;
    link->last_rx_seq = seq;
    link->have_last_rx = 1;

    (void)payload; /* 业务分发与 ACK 在 Task 3 实现 */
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

        if (link->online && (uint32_t)(now - link->last_rx_ms) > AIRCRAFT_LINK_TIMEOUT_MS)
        {
            link->online = 0;

            link->tx_head = 0;
            link->tx_tail = 0;
            link->tx_count = 0;
            for (uint8_t k = 0; k < AIRCRAFT_TX_QUEUE_DEPTH; k++)
            {
                link->tx_queue[k].inflight_sent = 0;
                link->tx_queue[k].retries = 0;
            }
            link->ack_head = 0;
            link->ack_tail = 0;
            link->ack_count = 0;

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
