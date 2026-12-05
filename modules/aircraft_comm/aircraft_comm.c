/**
 * @file aircraft_comm.c
 * @brief 4 路飞机链路: 复用 seasky_protocol 的视觉/上位机帧与 CRC, 无 seq/ACK.
 */
#include "aircraft_comm.h"

#include <string.h>

#include "cmsis_os.h"

struct AircraftLink
{
    USARTInstance *usart;
    AircraftComm_Config_s cfg;
    uint8_t tx_buf[AIRCRAFT_TX_BUFF_SIZE];
    uint32_t last_rx_ms;
    uint8_t online;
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

    if (n < OFFSET_BYTE || buf[0] != PROTOCOL_CMD_ID)
    {
        link->stats.parse_fail++;
        return;
    }

    uint16_t len = (uint16_t)buf[1] | ((uint16_t)buf[2] << 8); /* 含 flags 的 data 长度 */
    if (len < 2u || len > (uint16_t)(2u + 4u * AIRCRAFT_MAX_FLOATS) ||
        ((len - 2u) & 3u) != 0u)
    {
        link->stats.parse_fail++;
        return;
    }
    if (n < (uint16_t)(OFFSET_BYTE + len))
    {
        link->stats.parse_fail++;
        return;
    }

    uint16_t flags = 0;
    float data[AIRCRAFT_MAX_FLOATS] = {0};
    uint16_t cmd = get_protocol_info(buf, &flags, (uint8_t *)data);
    if (cmd == 0)
    {
        link->stats.parse_fail++;
        return;
    }

    link->last_rx_ms = osKernelSysTick();
    if (!link->online)
    {
        link->online = 1;
        if (link->cfg.on_link_change)
            link->cfg.on_link_change(link, 1);
    }
    link->stats.rx_ok++;

    switch (cmd)
    {
    case AIR_CMD_DRONE_STATUS:
    {
        Aircraft_DroneStatus_s msg = {
            .drone_id = link->cfg.drone_id,
            .state = (uint8_t)(flags >> 8),
            .battery_pct = (uint8_t)data[0],
            .battery_mv = (uint16_t)data[1],
            .mission_id = (uint16_t)data[2],
        };
        if (link->cfg.on_drone_status)
            link->cfg.on_drone_status(link, &msg);
        break;
    }
    case AIR_CMD_MISSION_REPORT:
    {
        Aircraft_MissionReport_s msg = {
            .drone_id = link->cfg.drone_id,
            .mission_id = (uint16_t)data[0],
            .result = (uint8_t)(flags >> 8),
            .hits_done = (uint8_t)(flags & 0xFF),
            .abort_reason = (uint8_t)data[1],
            .battery_end_pct = (uint8_t)data[2],
        };
        if (link->cfg.on_mission_report)
            link->cfg.on_mission_report(link, &msg);
        break;
    }
    case AIR_CMD_MISSION_ACK:
    {
        Aircraft_MissionAck_s msg = {
            .drone_id = link->cfg.drone_id,
            .mission_id = (uint16_t)data[0],
            .accepted = (uint8_t)(flags >> 8),
            .reason = (uint8_t)(flags & 0xFF),
        };
        if (link->cfg.on_mission_ack)
            link->cfg.on_mission_ack(link, &msg);
        break;
    }
    default:
        break;
    }
}

static uint8_t aircraft_send(AircraftLink *link, uint16_t cmd, uint16_t flags,
                             float *data, uint8_t float_num)
{
    if (link == NULL || link->usart == NULL || float_num > AIRCRAFT_MAX_FLOATS)
        return 1;
    if (link->usart->usart_handle->gState != HAL_UART_STATE_READY)
        return 1;

    uint16_t len = 0;
    get_protocol_send_data(cmd, flags, data, float_num, link->tx_buf, &len);
    if (len > AIRCRAFT_TX_BUFF_SIZE)
        return 1;

    USARTSend(link->usart, link->tx_buf, len, USART_TRANSFER_DMA);
    return 0;
}

uint8_t AircraftCommSendMissionAssign(AircraftLink *link, const Aircraft_MissionAssign_s *msg)
{
    if (link == NULL || msg == NULL)
        return 1;

    uint16_t flags = (uint16_t)(((uint16_t)(msg->drone_id & 0x0Fu) << 8) |
                                ((uint16_t)(msg->hit_count & 0x03u) << 4) |
                                ((uint16_t)(msg->target_part & 0x03u) << 1) |
                                (uint16_t)(msg->target_pos & 0x01u));
    float data[1] = {(float)msg->mission_id};
    return aircraft_send(link, AIR_CMD_MISSION_ASSIGN, flags, data, 1);
}

uint8_t AircraftCommSendPushOut(AircraftLink *link, const Aircraft_PushOutCmd_s *msg)
{
    if (link == NULL || msg == NULL)
        return 1;

    float data[1] = {(float)msg->mission_id};
    uint16_t flags = (uint16_t)(msg->will_push_out ? 1u : 0u);
    return aircraft_send(link, AIR_CMD_PUSH_OUT, flags, data, 1);
}

AircraftLink *AircraftCommRegister(const AircraftComm_Config_s *cfg)
{
    if (cfg == NULL || cfg->usart_handle == NULL || g_link_count >= AIRCRAFT_LINK_CNT)
        return NULL;

    uint8_t idx = g_link_count;
    AircraftLink *link = &g_links[idx];
    memset(link, 0, sizeof(*link));
    link->cfg = *cfg;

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
        if (link->online && (uint32_t)(now - link->last_rx_ms) > AIRCRAFT_LINK_TIMEOUT_MS)
        {
            link->online = 0;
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
