/**
 * @file aircraft_comm.c
 * @brief 4 路飞机链路: 复用 seasky_protocol 的视觉/上位机帧与 CRC, 无 seq/ACK.
 *        中断里只做解析与缓存, 业务在任务里通过 AircraftCommGet* 轮询.
 */
#include "aircraft_comm.h"

#include <string.h>

#define AIRCRAFT_LINK_TIMEOUT_MS 3000u//链路判离线的时间阈值
#define AIRCRAFT_RX_BUFF_SIZE    36u//链路模块自己用的收发缓冲区大小
#define AIRCRAFT_TX_BUFF_SIZE    36u
#define AIRCRAFT_MAX_FLOATS      3u//帧最多携带的浮点数据个数

struct AircraftLinkInstance
{
    USARTInstance *usart;
    uint8_t drone_id;
    uint8_t tx_buffer[AIRCRAFT_TX_BUFF_SIZE];
    uint32_t last_rx_ms;
    uint8_t rx_seen;

    AircraftMessage_s status_message;
    AircraftMessage_s report_message;
    AircraftMessage_s mission_ack_message;
    uint8_t status_updated;
    uint8_t report_updated;
    uint8_t mission_ack_updated;

    AircraftLinkStats_s stats;
};

static AircraftLinkInstance g_link_instances[AIRCRAFT_LINK_CNT];
static uint8_t g_link_count;

static void link_rx(AircraftLinkInstance *link_instance);

static void rx_cb_0(void) { link_rx(&g_link_instances[0]); }
static void rx_cb_1(void) { link_rx(&g_link_instances[1]); }
static void rx_cb_2(void) { link_rx(&g_link_instances[2]); }
static void rx_cb_3(void) { link_rx(&g_link_instances[3]); }

static usart_module_callback rx_cb_table[AIRCRAFT_LINK_CNT] = {rx_cb_0, rx_cb_1, rx_cb_2, rx_cb_3};

/* 把一条已校验的消息按命令字存入对应缓存槽 */
static void link_store(AircraftLinkInstance *link_instance, uint16_t cmd_id, uint16_t flags, float *payload)
{
    switch (cmd_id)
    {
    case AIR_CMD_DRONE_STATUS:
        link_instance->status_message = (AircraftMessage_s){0};
        link_instance->status_message.cmd_id = AIR_CMD_DRONE_STATUS;
        link_instance->status_message.drone_id = link_instance->drone_id;
        link_instance->status_message.battery_mv = (uint16_t)payload[1];
        link_instance->status_message.mission_id = (uint16_t)payload[2];
        link_instance->status_updated = 1;
        break;
    case AIR_CMD_MISSION_REPORT:
        link_instance->report_message = (AircraftMessage_s){0};
        link_instance->report_message.cmd_id = AIR_CMD_MISSION_REPORT;
        link_instance->report_message.drone_id = link_instance->drone_id;
        link_instance->report_message.mission_id = (uint16_t)payload[0];
        link_instance->report_message.result = (uint8_t)(flags >> 8);
        link_instance->report_updated = 1;
        break;
    case AIR_CMD_MISSION_ACK:
        link_instance->mission_ack_message = (AircraftMessage_s){0};
        link_instance->mission_ack_message.cmd_id = AIR_CMD_MISSION_ACK;
        link_instance->mission_ack_message.drone_id = link_instance->drone_id;
        link_instance->mission_ack_message.mission_id = (uint16_t)payload[0];
        link_instance->mission_ack_updated = 1;
        break;
    default:
        break;
    }
}

/* 串口接收回调: 一次回调里可能有多帧, 逐帧解析并重同步; 中断上下文只做轻量处理 */
static void link_rx(AircraftLinkInstance *link_instance)
{
    if (link_instance == NULL || link_instance->usart == NULL)
        return;

    uint8_t *recv_buf = link_instance->usart->recv_buff;
    uint16_t recv_len = link_instance->usart->last_recv_len;
    uint16_t offset = 0;

    while ((uint16_t)(offset + OFFSET_BYTE) <= recv_len)
    {
        uint8_t *frame = recv_buf + offset;

        if (frame[0] != PROTOCOL_CMD_ID)
        {
            offset++;
            continue;
        }

        uint16_t data_len = (uint16_t)frame[1] | ((uint16_t)frame[2] << 8);
        if (data_len < 2u ||
            data_len > (uint16_t)(2u + 4u * AIRCRAFT_MAX_FLOATS) ||
            ((data_len - 2u) & 3u) != 0u)
        {
            link_instance->stats.parse_fail_cnt++;
            offset++;
            continue;
        }

        uint16_t frame_len = (uint16_t)(OFFSET_BYTE + data_len);
        if ((uint16_t)(offset + frame_len) > recv_len)
            break; /* 剩余不足一帧, 等下一次回调 */

        uint16_t flags = 0;
        float payload[AIRCRAFT_MAX_FLOATS] = {0};
        uint16_t cmd_id = get_protocol_info(frame, &flags, (uint8_t *)payload);
        if (cmd_id == 0)
        {
            link_instance->stats.parse_fail_cnt++;
            offset++;
            continue;
        }

        link_instance->stats.rx_ok_cnt++;
        link_instance->last_rx_ms = HAL_GetTick();
        link_instance->rx_seen = 1;
        link_store(link_instance, cmd_id, flags, payload);
        offset = (uint16_t)(offset + frame_len);
    }
}

static uint8_t aircraft_send(AircraftLinkInstance *link_instance, uint16_t cmd_id, uint16_t flags,
                             float *payload, uint8_t float_num)
{
    if (link_instance == NULL || link_instance->usart == NULL || float_num > AIRCRAFT_MAX_FLOATS)
        return 1;
    if (link_instance->usart->usart_handle->gState != HAL_UART_STATE_READY)
        return 1;

    uint16_t frame_len = 0;
    get_protocol_send_data(cmd_id, flags, payload, float_num, link_instance->tx_buffer, &frame_len);
    USARTSend(link_instance->usart, link_instance->tx_buffer, frame_len, USART_TRANSFER_DMA);
    return 0;
}

uint8_t AircraftCommSend(AircraftLinkInstance *link_instance, const AircraftMessage_s *message)
{
    if (link_instance == NULL || message == NULL)
        return 1;

    float payload[1] = {(float)message->mission_id};

    switch (message->cmd_id)
    {
    case AIR_CMD_MISSION_ASSIGN:
    {
        uint16_t flags = (uint16_t)(((uint16_t)(message->drone_id & 0x0Fu) << 8) |
                                    ((uint16_t)(message->hit_count & 0x03u) << 4) |
                                    ((uint16_t)(message->target_part & 0x03u) << 1) |
                                    (uint16_t)(message->target_pos & 0x01u));
        return aircraft_send(link_instance, AIR_CMD_MISSION_ASSIGN, flags, payload, 1);
    }
    case AIR_CMD_PUSH_OUT:
        return aircraft_send(link_instance, AIR_CMD_PUSH_OUT,
                             (uint16_t)(message->will_push_out ? 1u : 0u), payload, 1);
    default:
        return 1;
    }
}

AircraftLinkInstance *AircraftCommRegister(UART_HandleTypeDef *usart_handle, uint8_t drone_id)
{
    if (usart_handle == NULL || g_link_count >= AIRCRAFT_LINK_CNT)
        return NULL;

    uint8_t link_index = g_link_count;
    AircraftLinkInstance *link_instance = &g_link_instances[link_index];
    memset(link_instance, 0, sizeof(*link_instance));
    link_instance->drone_id = drone_id;

    USART_Init_Config_s usart_config = {
        .recv_buff_size = AIRCRAFT_RX_BUFF_SIZE,
        .Init_Choice = USART_INIT_NORMAL,
        .usart_handle = usart_handle,
        .module_callback = rx_cb_table[link_index],
    };
    link_instance->usart = USARTRegister(&usart_config);
    if (link_instance->usart == NULL)
        return NULL;

    g_link_count++;
    return link_instance;
}

static uint8_t fetch_message(AircraftMessage_s *source, uint8_t *updated_flag, AircraftMessage_s *out_message)
{
    if (out_message == NULL || *updated_flag == 0)
        return 0;
    *out_message = *source;
    *updated_flag = 0;
    return 1;
}

uint8_t AircraftCommGetStatus(AircraftLinkInstance *link_instance, AircraftMessage_s *out_message)
{
    return link_instance ? fetch_message(&link_instance->status_message, &link_instance->status_updated, out_message) : 0;
}

uint8_t AircraftCommGetReport(AircraftLinkInstance *link_instance, AircraftMessage_s *out_message)
{
    return link_instance ? fetch_message(&link_instance->report_message, &link_instance->report_updated, out_message) : 0;
}

uint8_t AircraftCommGetMissionAck(AircraftLinkInstance *link_instance, AircraftMessage_s *out_message)
{
    return link_instance ? fetch_message(&link_instance->mission_ack_message, &link_instance->mission_ack_updated, out_message) : 0;
}

uint8_t AircraftCommIsOnline(const AircraftLinkInstance *link_instance)
{
    if (link_instance == NULL || !link_instance->rx_seen)
        return 0;
    return (uint32_t)(HAL_GetTick() - link_instance->last_rx_ms) <= AIRCRAFT_LINK_TIMEOUT_MS;
}

void AircraftCommGetStats(const AircraftLinkInstance *link_instance, AircraftLinkStats_s *out_stats)
{
    if (link_instance == NULL || out_stats == NULL)
        return;
    *out_stats = link_instance->stats;
}