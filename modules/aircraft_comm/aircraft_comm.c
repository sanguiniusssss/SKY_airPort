/**
 * @file aircraft_comm.c
 * @brief 4 路飞机链路: 复用 seasky_protocol 帧与 CRC, 双向同一固定数据包.
 *        中断里只解析并缓存整包, 业务在任务里用 AircraftCommGetMessage 轮询.
 */
#include "aircraft_comm.h"

#include <string.h>

#define AIRCRAFT_FRAME_FLOATS 7u   //统一数据包固定 7 个 float
#define AIRCRAFT_FRAME_BUFF   96u  //DMA 接收缓冲: 至少容纳两整帧(38*2=76)
#define AIRCRAFT_FRAME_SIZE   (OFFSET_BYTE + 2u + 4u * AIRCRAFT_FRAME_FLOATS)
#define AIRCRAFT_STAGE_BUFF   (AIRCRAFT_FRAME_BUFF + AIRCRAFT_FRAME_SIZE - 1u)

typedef struct
{
    uint32_t rx_ok_cnt;      //成功解析的帧数
    uint32_t parse_fail_cnt; //解析失败/校验丢弃次数
} AircraftLinkStats_s;

struct AircraftLinkInstance
{
    USARTInstance *usart;
    uint8_t drone_id;                     //这条链路对应哪一架飞机
    uint8_t tx_buffer[AIRCRAFT_FRAME_BUFF];
    uint8_t rx_stage[AIRCRAFT_STAGE_BUFF]; //跨回调半包缓存
    uint16_t rx_stage_len;
    AircraftMessage_s message;            //最新收到的整包
    volatile uint8_t message_updated;     //new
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

/* NaN/越界都返回 0(浮点比较对 NaN 恒为假) */
static uint8_t in_range(float value, float min, float max)
{
    return (value >= min && value <= max) ? 1u : 0u;
}

/* 校验并缓存一帧统一数据包; float_cnt 为该帧实际携带的 float 数.
 * 返回 1 表示业务有效并已存储(才计入 rx_ok_cnt). */
static uint8_t link_store(AircraftLinkInstance *link_instance, uint16_t cmd_id,
                          const float *payload, uint8_t float_cnt)
{
    if (cmd_id != AIRCRAFT_CMD_STATE || float_cnt < AIRCRAFT_FRAME_FLOATS)
        return 0; /* 未知命令或字段不全: 忽略 */

    float drone_id    = payload[0];
    float mission_id  = payload[1];
    float battery_mv  = payload[2];
    float result      = payload[3];
    float target_pos  = payload[4];
    float target_part = payload[5];
    float hit_count   = payload[6];

    /* 机号 1~4 且必须与链路绑定一致: 错位降落(飞机落到别的 pad)时拒绝 */
    if (!in_range(drone_id, 1.0f, (float)AIRCRAFT_LINK_CNT) ||
        (uint8_t)(drone_id + 0.5f) != link_instance->drone_id ||
        !in_range(mission_id, 0.0f, 65535.0f) ||
        !(battery_mv == 0.0f || in_range(battery_mv, 5000.0f, 30000.0f)) ||
        !in_range(result, 0.0f, (float)AIR_RESULT_DONE) ||
        !in_range(target_pos, (float)AIR_TARGET_R, (float)AIR_TARGET_B) ||
        !in_range(target_part, (float)AIR_PART_TOP, (float)AIR_PART_BOTTOM) ||
        !in_range(hit_count, 0.0f, 3.0f))
    {
        link_instance->stats.parse_fail_cnt++;
        return 0;
    }

    AircraftMessage_s message = {0};
    message.drone_id    = link_instance->drone_id; /* 身份以链路绑定为准 */
    message.mission_id  = (uint16_t)(mission_id + 0.5f);
    message.battery_mv  = (uint16_t)(battery_mv + 0.5f);
    message.result      = (uint8_t)(result + 0.5f);
    message.target_pos  = (uint8_t)(target_pos + 0.5f);
    message.target_part = (uint8_t)(target_part + 0.5f);
    message.hit_count   = (uint8_t)(hit_count + 0.5f);

    link_instance->message = message;
    link_instance->message_updated = 1;
    link_instance->stats.rx_ok_cnt++;
    return 1;
}

/* 串口接收回调: 把本次数据拼到残留缓存后逐帧解析; 尾部半包留到下一次回调 */
static void link_rx(AircraftLinkInstance *link_instance)
{
    if (link_instance == NULL || link_instance->usart == NULL)
        return;

    uint16_t n = link_instance->usart->last_recv_len;
    if (n > link_instance->usart->recv_buff_size)
        n = link_instance->usart->recv_buff_size;

    if ((uint32_t)link_instance->rx_stage_len + n > AIRCRAFT_STAGE_BUFF)
        link_instance->rx_stage_len = 0; /* 残留异常: 丢弃重置 */

    memcpy(link_instance->rx_stage + link_instance->rx_stage_len,
           link_instance->usart->recv_buff, n);
    link_instance->rx_stage_len = (uint16_t)(link_instance->rx_stage_len + n);

    uint8_t *recv_buf = link_instance->rx_stage;
    uint16_t recv_len = link_instance->rx_stage_len;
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
            data_len > (uint16_t)(2u + 4u * AIRCRAFT_FRAME_FLOATS) ||
            ((data_len - 2u) & 3u) != 0u)
        {
            link_instance->stats.parse_fail_cnt++;
            offset++;
            continue;
        }

        uint16_t frame_len = (uint16_t)(OFFSET_BYTE + data_len);
        if ((uint16_t)(offset + frame_len) > recv_len)
            break; /* 剩余不足一帧, 留在缓存等下一次回调 */

        uint16_t flags = 0;
        float payload[AIRCRAFT_FRAME_FLOATS] = {0};
        uint16_t cmd_id = get_protocol_info(frame, &flags, (uint8_t *)payload);
        if (cmd_id == 0)
        {
            link_instance->stats.parse_fail_cnt++;
            offset++;
            continue;
        }

        link_store(link_instance, cmd_id, payload, (uint8_t)((data_len - 2u) / 4u));
        offset = (uint16_t)(offset + frame_len);
    }

    /* 保留未消费的尾部(半帧/帧头候选), 等下一次回调拼接 */
    uint16_t left = (uint16_t)(recv_len - offset);
    if (left > 0 && offset > 0)
        memmove(link_instance->rx_stage, link_instance->rx_stage + offset, left);
    link_instance->rx_stage_len = left;
}

uint8_t AircraftCommSend(AircraftLinkInstance *link_instance, const AircraftMessage_s *message)
{
    if (link_instance == NULL || link_instance->usart == NULL || message == NULL)
        return 1;
    if (link_instance->usart->usart_handle->gState != HAL_UART_STATE_READY)
        return 1;

    float payload[AIRCRAFT_FRAME_FLOATS] = {
        (float)message->drone_id,
        (float)message->mission_id,
        (float)message->battery_mv,
        (float)message->result,
        (float)message->target_pos,
        (float)message->target_part,
        (float)message->hit_count,
    };

    uint16_t frame_len = 0;
    get_protocol_send_data(AIRCRAFT_CMD_STATE, 0, payload, AIRCRAFT_FRAME_FLOATS,
                           link_instance->tx_buffer, &frame_len);
    return USARTSend(link_instance->usart, link_instance->tx_buffer, frame_len,
                     USART_TRANSFER_DMA) == HAL_OK ? 0u : 1u;
}

/* 注册一条链路: 按调用顺序占用静态实例槽(0~3), 绑定硬件串口与中断回调; 失败返回 NULL */
AircraftLinkInstance *AircraftCommRegister(UART_HandleTypeDef *usart_handle, uint8_t drone_id)
{
    /* 硬件无效或实例槽已满(AIRCRAFT_LINK_CNT 路), 拒绝注册 */
    if (usart_handle == NULL || g_link_count >= AIRCRAFT_LINK_CNT)
        return NULL;

    /* 领取下一个静态实例槽(g_link_count 既是槽下标, 又对应 rx_cb_table 下标), 清零复位防残留 */
    AircraftLinkInstance *link_instance = &g_link_instances[g_link_count];
    memset(link_instance, 0, sizeof(*link_instance));
    link_instance->drone_id = drone_id; /* 烙上本链路的机号身份 */

    /* 中断回调与实例下标一一对应 */
    USART_Init_Config_s usart_config = {
        .recv_buff_size = AIRCRAFT_FRAME_BUFF,
        .Init_Choice = USART_INIT_NORMAL,
        .usart_handle = usart_handle,
        .module_callback = rx_cb_table[g_link_count],
    };
    link_instance->usart = USARTRegister(&usart_config);
    if (link_instance->usart == NULL)
        return NULL; /* 底层注册失败: 不消耗实例槽 */

    g_link_count++; /* 注册成功数 +1, 供下一次注册分配下一个槽 */
    return link_instance;
}

uint8_t AircraftCommGetMessage(AircraftLinkInstance *link_instance, AircraftMessage_s *out_message)
{
    if (link_instance == NULL || out_message == NULL)
        return 0;

    /* 拷包时短暂关中断, 避免拷到中断正在写的半新半旧数据 */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint8_t has_message = link_instance->message_updated;
    if (has_message)
    {
        *out_message = link_instance->message;
        link_instance->message_updated = 0;
    }
    if (!primask)
        __enable_irq();

    return has_message;
}
