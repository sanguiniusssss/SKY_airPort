/**
 * @file rm_referee.c
 * @brief 2027 裁判系统串口解析：变长 data_length、多帧、CRC8/CRC16。
 */
#include "rm_referee.h"
#include "string.h"
#include "crc_ref.h"
#include "bsp_usart.h"
#include "FreeRTOS.h"
#include "task.h"
#include "daemon.h"
#include "bsp_log.h"
#include "cmsis_os.h"

#define RE_RX_BUFFER_SIZE 512u

static USARTInstance *referee_usart_instance;
static DaemonInstance *referee_daemon;
static referee_info_t referee_info;

/* 每成功解析一帧关键命令加 1，供上层做单命令 STALE 判断 */
static volatile uint32_t s_cmd_counter[REFEREE_CMD_COUNT];
static volatile uint32_t s_cmd_tick[REFEREE_CMD_COUNT]; /* 该命令最近一次收到时的 HAL tick */
static volatile uint32_t s_last_rx_tick;                 /* 最近收到任意裁判帧的 tick */
static volatile uint8_t  s_ever_rx;

/* 跨回调半包缓存: BSP 每次回调后清 recv_buff, 尾部字节需在回调内保存 */
#define RE_RX_STAGE_SIZE 1024u
static uint8_t  s_rx_stage[RE_RX_STAGE_SIZE];
static uint16_t s_rx_stage_len;

/**
 * @brief 解析一段已通过帧头/CRC 校验的数据段。
 * @param cmd_id      命令码
 * @param data        数据段首地址
 * @param data_length 帧头中的 data_length（小端 u16）
 * @note  每条命令先校验长度再 memcpy，防止协议变更或半包导致越界。
 */
static void JudgeParseCommand(uint16_t cmd_id, uint8_t *data, uint16_t data_length)
{
    referee_info.CmdID = cmd_id;

    switch (cmd_id)
    {
    case ID_game_state:
        if (data_length >= LEN_game_state)
        {
            memcpy(&referee_info.GameState, data, LEN_game_state);
            s_cmd_counter[REFEREE_CMD_GAME_STATE]++;
            s_cmd_tick[REFEREE_CMD_GAME_STATE] = HAL_GetTick();
        }
        break;
    case ID_game_result:
        if (data_length >= LEN_game_result)
            memcpy(&referee_info.GameResult, data, LEN_game_result);
        break;
    case ID_game_robot_survivors:
        if (data_length >= LEN_game_robot_HP)
        {
            memcpy(&referee_info.GameRobotHP, data, LEN_game_robot_HP);
            s_cmd_counter[REFEREE_CMD_GAME_ROBOT_HP]++;
            s_cmd_tick[REFEREE_CMD_GAME_ROBOT_HP] = HAL_GetTick();
        }
        break;
    case ID_event_data:
        if (data_length >= LEN_event_data)
        {
            memcpy(&referee_info.EventData, data, LEN_event_data);
            s_cmd_counter[REFEREE_CMD_EVENT_DATA]++;
            s_cmd_tick[REFEREE_CMD_EVENT_DATA] = HAL_GetTick();
        }
        break;
    case ID_referee_warning:
        if (data_length >= LEN_referee_warning)
            memcpy(&referee_info.RefereeWarning, data, LEN_referee_warning);
        break;
    case ID_dart_info:
        if (data_length >= LEN_dart_info)
            memcpy(&referee_info.DartInfo, data, LEN_dart_info);
        break;
    case ID_game_robot_state:
        if (data_length >= LEN_game_robot_state)
            memcpy(&referee_info.GameRobotState, data, LEN_game_robot_state);
        break;
    case ID_power_heat_data:
        if (data_length >= LEN_power_heat_data)
            memcpy(&referee_info.PowerHeatData, data, LEN_power_heat_data);
        break;
    case ID_game_robot_pos:
        if (data_length >= LEN_game_robot_pos)
            memcpy(&referee_info.GameRobotPos, data, LEN_game_robot_pos);
        break;
    case ID_buff_musk:
        if (data_length >= LEN_buff_musk)
        {
            memcpy(&referee_info.BuffMusk, data, LEN_buff_musk);
            s_cmd_counter[REFEREE_CMD_BUFF_MUSK]++;
            s_cmd_tick[REFEREE_CMD_BUFF_MUSK] = HAL_GetTick();
        }
        break;
    case ID_robot_hurt:
        if (data_length >= LEN_robot_hurt)
            memcpy(&referee_info.RobotHurt, data, LEN_robot_hurt);
        break;
    case ID_shoot_data:
        if (data_length >= LEN_shoot_data)
            memcpy(&referee_info.ShootData, data, LEN_shoot_data);
        break;
    case ID_projectile_allowance:
        if (data_length >= LEN_projectile_allowance)
            memcpy(&referee_info.ProjectileAllowance, data, LEN_projectile_allowance);
        break;
    case ID_rfid_status:
        if (data_length >= LEN_rfid_status)
            memcpy(&referee_info.RfidStatus, data, LEN_rfid_status);
        break;
    case ID_dart_client_cmd:
        if (data_length >= LEN_dart_client_cmd)
            memcpy(&referee_info.DartClientCmd, data, LEN_dart_client_cmd);
        break;
    case ID_ground_robot_position:
        if (data_length >= LEN_ground_robot_position)
            memcpy(&referee_info.GroundRobotPosition, data, LEN_ground_robot_position);
        break;
    case ID_radar_mark_data:
        if (data_length >= LEN_radar_mark_data)
            memcpy(&referee_info.RadarMarkData, data, LEN_radar_mark_data);
        break;
    case ID_sentry_info:
        if (data_length >= LEN_sentry_info)
            memcpy(&referee_info.SentryInfo, data, LEN_sentry_info);
        break;
    case ID_radar_info:
        if (data_length >= LEN_radar_info)
            memcpy(&referee_info.RadarInfo, data, LEN_radar_info);
        break;
    case ID_student_interactive:
    {
        uint16_t content_len;
        if (data_length < LEN_interactive_header)
            break;
        /* 0x0301 内容段变长：先取 6 字节头，再把剩余内容截断到 112 字节保存 */
        memcpy(&referee_info.ReceiveData.datahead, data, LEN_interactive_header);
        content_len = data_length - LEN_interactive_header;
        if (content_len > ROBOT_INTERACTION_DATA_MAX_LEN)
            content_len = ROBOT_INTERACTION_DATA_MAX_LEN;
        referee_info.ReceiveData.data_length = content_len;
        memcpy(referee_info.ReceiveData.Data, data + LEN_interactive_header, content_len);
        break;
    }
    case ID_map_command:
        if (data_length >= LEN_map_command)
            memcpy(&referee_info.MapCommand, data, LEN_map_command);
        break;
    case ID_map_radar_data:
        if (data_length >= LEN_map_radar_data)
            memcpy(&referee_info.MapRadarData, data, LEN_map_radar_data);
        break;
    case ID_map_path_data:
        if (data_length >= LEN_map_path_data)
            memcpy(&referee_info.MapPathData, data, LEN_map_path_data);
        break;
    case ID_map_custom_info:
        if (data_length >= LEN_map_custom_info)
            memcpy(&referee_info.MapCustomInfo, data, LEN_map_custom_info);
        break;
    case ID_robot_custom_data:
        if (data_length >= LEN_robot_custom_data)
            memcpy(&referee_info.RobotCustomData, data, LEN_robot_custom_data);
        break;
    case ID_custom_client_cmd:
        if (data_length >= LEN_custom_client_cmd)
            memcpy(&referee_info.CustomClientCmd, data, LEN_custom_client_cmd);
        break;
    case ID_radar_enemy_position:
        if (data_length >= LEN_radar_enemy_position)
            memcpy(&referee_info.RadarEnemyPosition, data, LEN_radar_enemy_position);
        break;
    case ID_radar_enemy_hp:
        if (data_length >= LEN_radar_enemy_hp)
            memcpy(&referee_info.RadarEnemyHP, data, LEN_radar_enemy_hp);
        break;
    case ID_radar_enemy_ammo:
        if (data_length >= LEN_radar_enemy_ammo)
            memcpy(&referee_info.RadarEnemyAmmo, data, LEN_radar_enemy_ammo);
        break;
    case ID_radar_enemy_macro:
        if (data_length >= LEN_radar_enemy_macro)
            memcpy(&referee_info.RadarEnemyMacro, data, LEN_radar_enemy_macro);
        break;
    case ID_radar_enemy_buff:
        if (data_length >= LEN_radar_enemy_buff)
            memcpy(&referee_info.RadarEnemyBuff, data, LEN_radar_enemy_buff);
        break;
    case ID_radar_enemy_key:
        if (data_length >= LEN_radar_enemy_key)
            memcpy(&referee_info.RadarEnemyKey, data, LEN_radar_enemy_key);
        break;
    default:
        break;
    }
}

/**
 * @brief 在接收缓冲中按帧滑动解析。
 * @param buff 本次实际接收到的数据
 * @param len  实际接收长度（来自 USARTInstance.last_recv_len）
 * @note  支持一次 IDLE 收到多帧，也支持帧头错位后的重新同步。
 *        data_length 必须按小端 u16 解析，0x0310 可达 300 字节。
 */
static uint16_t JudgeReadData(uint8_t *buff, uint16_t len)
{
    uint16_t offset = 0;

    if (buff == NULL)
        return 0;

    while ((uint16_t)(len - offset) >= (LEN_HEADER + LEN_CMDID + LEN_TAIL))
    {
        uint8_t *frame = buff + offset;
        uint16_t remain = (uint16_t)(len - offset);
        uint16_t data_length;
        uint16_t frame_len;
        uint16_t cmd_id;

        /* 未对齐到帧头或帧头 CRC8 错误：向后滑动一字节重新同步 */
        if (frame[SOF] != REFEREE_SOF ||
            Verify_CRC8_Check_Sum(frame, LEN_HEADER) == FALSE)
        {
            offset++;
            continue;
        }

        /* data_length 为小端 u16；旧代码只读低字节，长帧会错 */
        data_length = (uint16_t)frame[DATA_LENGTH] |
                      ((uint16_t)frame[DATA_LENGTH + 1] << 8);
        if (data_length > RE_RX_STAGE_SIZE - LEN_HEADER - LEN_CMDID - LEN_TAIL)
        {
            offset++;
            continue;
        }
        frame_len = (uint16_t)(LEN_HEADER + LEN_CMDID + data_length + LEN_TAIL);

        /* 半包（一般不会出现在 IDLE 接收中），等待下一次接收 */
        if (frame_len > remain)
            break;

        /* 帧尾 CRC16 错误：向后滑动一字节 */
        if (Verify_CRC16_Check_Sum(frame, frame_len) == FALSE)
        {
            offset++;
            continue;
        }

        DaemonReload(referee_daemon);
        s_last_rx_tick = HAL_GetTick();
        s_ever_rx = 1;
        memcpy(&referee_info.FrameHeader, frame, LEN_HEADER);
        cmd_id = (uint16_t)frame[CMD_ID_Offset] |
                 ((uint16_t)frame[CMD_ID_Offset + 1] << 8);
        JudgeParseCommand(cmd_id, frame + DATA_Offset, data_length);

        /* 跳到下一帧 */
        offset = (uint16_t)(offset + frame_len);
    }

    return (uint16_t)(len - offset);
}

/* 串口 IDLE/DMA 接收回调：把本次数据拼到缓存尾部流式解析, 残留半包留到下次 */
static void RefereeRxCallback()
{
    uint16_t n = referee_usart_instance->last_recv_len;
    uint16_t total, left;

    if (n > RE_RX_BUFFER_SIZE)
        n = RE_RX_BUFFER_SIZE;
    if ((uint32_t)s_rx_stage_len + n > RE_RX_STAGE_SIZE)
        s_rx_stage_len = 0; /* 溢出保护: 丢弃旧残留 */

    memcpy(s_rx_stage + s_rx_stage_len, referee_usart_instance->recv_buff, n);
    total = (uint16_t)(s_rx_stage_len + n);
    left = JudgeReadData(s_rx_stage, total);

    if (left > 0 && left < total)
        memmove(s_rx_stage, s_rx_stage + (total - left), left);
    s_rx_stage_len = left;
}

/* daemon 超时：重新启动串口接收，恢复掉线后的数据流 */
static void RefereeLostCallback(void *arg)
{
    (void)arg;
    USARTServiceInit(referee_usart_instance);
    LOGWARNING("[rm_ref] lost referee data");
}

/**
 * @brief 初始化裁判系统串口。
 * @param referee_usart_handle 通常为 &huart4（机场项目: 裁判系统接 UART4）
 * @return 解析结果缓存指针
 */
referee_info_t *RefereeInit(UART_HandleTypeDef *referee_usart_handle)
{
    USART_Init_Config_s conf;
    Daemon_Init_Config_s daemon_conf;

    memset(&conf, 0, sizeof(conf));
    memset(&daemon_conf, 0, sizeof(daemon_conf));
    conf.module_callback = RefereeRxCallback;
    conf.usart_handle = referee_usart_handle;
    conf.recv_buff_size = RE_RX_BUFFER_SIZE;
    conf.Init_Choice = USART_INIT_NORMAL;
    referee_usart_instance = USARTRegister(&conf);

    daemon_conf.callback = RefereeLostCallback;
    daemon_conf.owner_id = referee_usart_instance;
    daemon_conf.reload_count = 100; // DaemonTask 100Hz → 约 1s 无帧判离线
    referee_daemon = DaemonRegister(&daemon_conf);

    return &referee_info;
}

/**
 * @brief 裁判系统数据是否在线。
 * @return true 表示最近 1s 内收到过裁判帧。
 */
bool RefereeIsOnline(void)
{
    if (!s_ever_rx)
        return false;
    /* 不依赖 DaemonTask(机场模式未启动): 按最近一帧时间判离线 */
    return (uint32_t)(HAL_GetTick() - s_last_rx_tick) <= 1000u;
}

/* 读取关键命令接收计数；越界返回 0 */
uint32_t RefereeGetCommandCounter(RefereeCommand_e cmd)
{
    if ((uint8_t)cmd >= REFEREE_CMD_COUNT)
        return 0;
    return s_cmd_counter[cmd];
}

/* 读取关键命令最近一次收到时的 HAL tick；越界返回 0 */
uint32_t RefereeGetCommandTick(RefereeCommand_e cmd)
{
    if ((uint8_t)cmd >= REFEREE_CMD_COUNT)
        return 0;
    return s_cmd_tick[cmd];
}

/**
 * @brief 发送裁判系统上行数据（0x0301/UI）。
 * @note 2027 规定 0x0301 上行频率上限 30Hz，35ms 间隔约 28.6Hz。
 */
void RefereeSend(uint8_t *send, uint16_t tx_len)
{
    USARTSend(referee_usart_instance, send, tx_len, USART_TRANSFER_DMA);
    osDelay(35);
}
