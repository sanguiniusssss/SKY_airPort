/**
 * @file aircraft_comm.c
 * @brief 4 路飞机链路: 复用 seasky_protocol 的视觉/上位机帧与 CRC, 无 seq/ACK.
 *        中断里只做解析与缓存, 业务在任务里通过 AircraftCommGet* 轮询.
 */
#include "aircraft_comm.h"

#include <string.h>

#include "cmsis_os.h"

#define LINK_TIMEOUT_MS 3000u
#define RX_BUFF_SIZE    36u
#define TX_BUFF_SIZE    36u
#define MAX_FLOATS      3u

struct AircraftLink
{
    USARTInstance *usart;
    uint8_t drone_id;
    uint8_t tx_buf[TX_BUFF_SIZE];
    uint32_t last_rx_ms;
    uint8_t seen;

    AircraftMsg_s status;
    AircraftMsg_s report;
    AircraftMsg_s ack;
    uint8_t status_new;
    uint8_t report_new;
    uint8_t ack_new;

    AircraftLinkStats_s stats;
};

static AircraftLink g_links[AIRCRAFT_LINK_CNT];
static uint8_t g_link_count;

static void link_rx(AircraftLink *link);

static void rx_cb_0(void) { link_rx(&g_links[0]); }
static void rx_cb_1(void) { link_rx(&g_links[1]); }
static void rx_cb_2(void) { link_rx(&g_links[2]); }
static void rx_cb_3(void) { link_rx(&g_links[3]); }

static usart_module_callback rx_cb_table[AIRCRAFT_LINK_CNT] = {rx_cb_0, rx_cb_1, rx_cb_2, rx_cb_3};

static void link_rx(AircraftLink *link)
{
    if (link == NULL || link->usart == NULL)
        return;

    uint8_t *buf = link->usart->recv_buff;
    uint16_t n = link->usart->last_recv_len;
    uint16_t len = 0;

    if (n >= OFFSET_BYTE && buf[0] == PROTOCOL_CMD_ID)
        len = (uint16_t)buf[1] | ((uint16_t)buf[2] << 8); /* 含 flags 的 data 长度 */

    if (len < 2u || len > (uint16_t)(2u + 4u * MAX_FLOATS) ||
        ((len - 2u) & 3u) != 0u || n < (uint16_t)(OFFSET_BYTE + len))
    {
        link->stats.parse_fail++;
        return;
    }

    uint16_t flags = 0;
    float data[MAX_FLOATS] = {0};
    uint16_t cmd = get_protocol_info(buf, &flags, (uint8_t *)data);
    if (cmd == 0)
    {
        link->stats.parse_fail++;
        return;
    }

    link->stats.rx_ok++;
    link->last_rx_ms = osKernelSysTick();
    link->seen = 1;

    switch (cmd)
    {
    case AIR_CMD_DRONE_STATUS:
        link->status = (AircraftMsg_s){0};
        link->status.cmd = AIR_CMD_DRONE_STATUS;
        link->status.drone_id = link->drone_id;
        link->status.state = (uint8_t)(flags >> 8);
        link->status.battery_pct = (uint8_t)data[0];
        link->status.battery_mv = (uint16_t)data[1];
        link->status.mission_id = (uint16_t)data[2];
        link->status_new = 1;
        break;
    case AIR_CMD_MISSION_REPORT:
        link->report = (AircraftMsg_s){0};
        link->report.cmd = AIR_CMD_MISSION_REPORT;
        link->report.drone_id = link->drone_id;
        link->report.mission_id = (uint16_t)data[0];
        link->report.result = (uint8_t)(flags >> 8);
        link->report.hits_done = (uint8_t)(flags & 0xFF);
        link->report.abort_reason = (uint8_t)data[1];
        link->report.battery_end_pct = (uint8_t)data[2];
        link->report_new = 1;
        break;
    case AIR_CMD_MISSION_ACK:
        link->ack = (AircraftMsg_s){0};
        link->ack.cmd = AIR_CMD_MISSION_ACK;
        link->ack.drone_id = link->drone_id;
        link->ack.mission_id = (uint16_t)data[0];
        link->ack.accepted = (uint8_t)(flags >> 8);
        link->ack.reason = (uint8_t)(flags & 0xFF);
        link->ack_new = 1;
        break;
    default:
        break;
    }
}

static uint8_t aircraft_send(AircraftLink *link, uint16_t cmd, uint16_t flags,
                             float *data, uint8_t float_num)
{
    if (link == NULL || link->usart == NULL || float_num > MAX_FLOATS)
        return 1;
    if (link->usart->usart_handle->gState != HAL_UART_STATE_READY)
        return 1;

    uint16_t len = 0;
    get_protocol_send_data(cmd, flags, data, float_num, link->tx_buf, &len);
    USARTSend(link->usart, link->tx_buf, len, USART_TRANSFER_DMA);
    return 0;
}

uint8_t AircraftCommSend(AircraftLink *link, const AircraftMsg_s *msg)
{
    if (link == NULL || msg == NULL)
        return 1;

    float data[1] = {(float)msg->mission_id};

    switch (msg->cmd)
    {
    case AIR_CMD_MISSION_ASSIGN:
    {
        uint16_t flags = (uint16_t)(((uint16_t)(msg->drone_id & 0x0Fu) << 8) |
                                    ((uint16_t)(msg->hit_count & 0x03u) << 4) |
                                    ((uint16_t)(msg->target_part & 0x03u) << 1) |
                                    (uint16_t)(msg->target_pos & 0x01u));
        return aircraft_send(link, AIR_CMD_MISSION_ASSIGN, flags, data, 1);
    }
    case AIR_CMD_PUSH_OUT:
        return aircraft_send(link, AIR_CMD_PUSH_OUT,
                             (uint16_t)(msg->will_push_out ? 1u : 0u), data, 1);
    default:
        return 1;
    }
}

AircraftLink *AircraftCommRegister(UART_HandleTypeDef *usart_handle, uint8_t drone_id)
{
    if (usart_handle == NULL || g_link_count >= AIRCRAFT_LINK_CNT)
        return NULL;

    uint8_t idx = g_link_count;
    AircraftLink *link = &g_links[idx];
    memset(link, 0, sizeof(*link));
    link->drone_id = drone_id;

    USART_Init_Config_s u = {
        .recv_buff_size = RX_BUFF_SIZE,
        .Init_Choice = USART_INIT_NORMAL,
        .usart_handle = usart_handle,
        .module_callback = rx_cb_table[idx],
    };
    link->usart = USARTRegister(&u);
    if (link->usart == NULL)
        return NULL;

    g_link_count++;
    return link;
}

static uint8_t fetch(AircraftMsg_s *src, uint8_t *flag, AircraftMsg_s *out)
{
    if (out == NULL || *flag == 0)
        return 0;
    *out = *src;
    *flag = 0;
    return 1;
}

uint8_t AircraftCommGetStatus(AircraftLink *link, AircraftMsg_s *out)
{
    return link ? fetch(&link->status, &link->status_new, out) : 0;
}

uint8_t AircraftCommGetReport(AircraftLink *link, AircraftMsg_s *out)
{
    return link ? fetch(&link->report, &link->report_new, out) : 0;
}

uint8_t AircraftCommGetAck(AircraftLink *link, AircraftMsg_s *out)
{
    return link ? fetch(&link->ack, &link->ack_new, out) : 0;
}

uint8_t AircraftCommIsOnline(const AircraftLink *link)
{
    if (link == NULL || !link->seen)
        return 0;
    return (uint32_t)(osKernelSysTick() - link->last_rx_ms) <= LINK_TIMEOUT_MS;
}

void AircraftCommGetStats(const AircraftLink *link, AircraftLinkStats_s *out)
{
    if (link == NULL || out == NULL)
        return;
    *out = link->stats;
}
