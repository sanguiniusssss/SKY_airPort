/**
 * @file aircraft_comm.c
 * @brief 4 路飞机链路: 复用 seasky_protocol 的视觉/上位机帧与 CRC, 无 seq/ACK.
 *        中断里只做解析与缓存, 业务在任务里通过 AircraftCommGet* 轮询.
 */
#include "aircraft_comm.h"

#include <string.h>

#include "cmsis_os.h"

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

/* 串口接收回调的解析核心: 校验->解帧->按命令分流缓存->置"新到"标志. 由中断上下文调用, 只做轻量解析不阻塞 */
static void link_rx(AircraftLinkInstance *link_instance)
{
    if (link_instance == NULL || link_instance->usart == NULL)
        return;// 非法链路(未注册/串口对象缺失)直接放弃

    uint8_t *recv_buf = link_instance->usart->recv_buff;// 指向底层DMA接收缓冲区(本次数据已就绪)
    uint16_t recv_len = link_instance->usart->last_recv_len;// 本次实际接收字节数
    uint16_t data_len = 0;// 帧内 data 区长度(含 flags 两个字节, 不含帧头/CRC/CRC16)

    /* 首轮校验: 接收长度必须至少够到 data_len 字段本身, 且帧头必须是协议魔数 A5 */
    if (recv_len >= OFFSET_BYTE && recv_buf[0] == PROTOCOL_CMD_ID)
        data_len = (uint16_t)recv_buf[1] | ((uint16_t)recv_buf[2] << 8); /* 含 flags 的 data 长度(小端序拼接) */

    /* 四重长度/对齐校验: ① data_len>=2(至少含flags) ② 不超过最大浮点数上限(2+4*3=14B)
     * ③ data_len-2 必须是4的倍数(float对齐) ④ 整帧实际长度必须够 data_len (+5B帧头CRC16) */
    if (data_len < 2u || 
        data_len > (uint16_t)(2u + 4u * AIRCRAFT_MAX_FLOATS) ||
        ((data_len - 2u) & 3u) != 0u || 
        recv_len < (uint16_t)(OFFSET_BYTE + data_len))
    {
        link_instance->stats.parse_fail_cnt++;// 非法帧: 统计失败次数后丢弃
        return;
    }

    uint16_t flags = 0;// 解帧输出的控制位域(状态/结果/应答信息存于此)
    float payload[AIRCRAFT_MAX_FLOATS] = {0};// 解帧输出的数据区(最多3个float)
    uint16_t cmd_id = get_protocol_info(recv_buf, &flags, (uint8_t *)payload);// CRC8/CRC16校验通过后解出命令字
    if (cmd_id == 0)
    {
        link_instance->stats.parse_fail_cnt++;//解析失败次数: CRC校验不过/帧头错误返回0
        return;
    }

    link_instance->stats.rx_ok_cnt++;//解析成功次数
    link_instance->last_rx_ms = osKernelSysTick();//记录最近一次接收时间(供在线判定使用)
    link_instance->rx_seen = 1;//标记链路在线(首帧闩锁, 此后才有"离线"可言)

    switch (cmd_id)// 按命令字分流到对应消息缓存槽
    {
    case AIR_CMD_DRONE_STATUS:// 机->库 状态上报帧
        link_instance->status_message = (AircraftMessage_s){0};// 整体清零缓存槽, 防上一帧残留
        link_instance->status_message.cmd_id = AIR_CMD_DRONE_STATUS;// 打类型标签
        link_instance->status_message.drone_id = link_instance->drone_id;// 机号由链路实例回填(无需对端携带)
        link_instance->status_message.battery_mv = (uint16_t)payload[1];// 电池电压mV(float强转截断)
        link_instance->status_message.mission_id = (uint16_t)payload[2];// 当前任务编号
        link_instance->status_updated = 1;// 置"新到"标志, 通知任务侧可读取
        break;
    case AIR_CMD_MISSION_REPORT:// 机->库 任务结果汇报帧
        link_instance->report_message = (AircraftMessage_s){0};// 整体清零缓存槽
        link_instance->report_message.cmd_id = AIR_CMD_MISSION_REPORT;// 打类型标签
        link_instance->report_message.drone_id = link_instance->drone_id;// 机号回填
        link_instance->report_message.mission_id = (uint16_t)payload[0];// 本次任务编号
        link_instance->report_message.result = (uint8_t)(flags >> 8);// 任务结果(取flags高字节)
        link_instance->report_updated = 1;// 置"新到"标志
        break;
    case AIR_CMD_MISSION_ACK:// 机->库 指令应答帧
        link_instance->mission_ack_message = (AircraftMessage_s){0};// 整体清零缓存槽
        link_instance->mission_ack_message.cmd_id = AIR_CMD_MISSION_ACK;// 打类型标签
        link_instance->mission_ack_message.drone_id = link_instance->drone_id;// 机号回填
        link_instance->mission_ack_message.mission_id = (uint16_t)payload[0];// 应答对应的任务编号
        link_instance->mission_ack_updated = 1;// 置"新到"标志
        break;
    default:// 未知命令字: 已被cmd_id==0拦截, 其余一律静默忽略
        break;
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
    return (uint32_t)(osKernelSysTick() - link_instance->last_rx_ms) <= AIRCRAFT_LINK_TIMEOUT_MS;
}

void AircraftCommGetStats(const AircraftLinkInstance *link_instance, AircraftLinkStats_s *out_stats)
{
    if (link_instance == NULL || out_stats == NULL)
        return;
    *out_stats = link_instance->stats;
}