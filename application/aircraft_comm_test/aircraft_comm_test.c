/**
 * @file aircraft_comm_test.c
 * @brief 临时通信测试应用: 注册 4 条链路, 每 2s 下发固定 MissionAssign, 打印回包.
 *        由 AIRCRAFT_COMM_TEST 宏控制; 验证通过后置 0.
 */
#include "aircraft_comm_test.h"

#include "aircraft_comm.h"
#include "usart.h"
#include "bsp_log.h"
#include "cmsis_os.h"

#define TEST_SEND_PERIOD_MS 2000u

static AircraftLink *test_link[AIRCRAFT_LINK_CNT];

static uint8_t drone_of(AircraftLink *link)
{
    for (uint8_t i = 0; i < AIRCRAFT_LINK_CNT; i++)
        if (test_link[i] == link)
            return (uint8_t)(i + 1u);
    return 0;
}

static void on_drone_status(AircraftLink *link, const Aircraft_DroneStatus_s *msg)
{
    LOGINFO("[aircraft] drone=%u status state=%u battery=%u%% mv=%u mission=%u",
            drone_of(link), msg->drone_id, msg->state, msg->battery_pct,
            msg->battery_mv, msg->mission_id);
}

static void on_mission_report(AircraftLink *link, const Aircraft_MissionReport_s *msg)
{
    LOGINFO("[aircraft] drone=%u report mission=%u result=%u hits=%u abort=%u batt=%u%%",
            drone_of(link), msg->mission_id, msg->result, msg->hits_done,
            msg->abort_reason, msg->battery_end_pct);
}

static void on_mission_ack(AircraftLink *link, const Aircraft_MissionAck_s *msg)
{
    LOGINFO("[aircraft] drone=%u mission_ack id=%u accepted=%u reason=%u",
            drone_of(link), msg->mission_id, msg->accepted, msg->reason);
}

static void on_tx_fail(AircraftLink *link, uint8_t type, uint16_t seq, uint8_t reason)
{
    LOGWARNING("[aircraft] drone=%u tx_fail type=0x%02X seq=%u reason=%u",
               drone_of(link), type, seq, reason);
}

static void on_link_change(AircraftLink *link, uint8_t online)
{
    LOGINFO("[aircraft] drone=%u link %s", drone_of(link), online ? "online" : "offline");
}

void AircraftCommTestInit(void)
{
    AircraftComm_Config_s cfg = {0};
    cfg.on_drone_status = on_drone_status;
    cfg.on_mission_report = on_mission_report;
    cfg.on_mission_ack = on_mission_ack;
    cfg.on_tx_fail = on_tx_fail;
    cfg.on_link_change = on_link_change;

    cfg.usart_handle = &huart1;
    cfg.drone_id = 1;
    test_link[0] = AircraftCommRegister(&cfg);

    cfg.usart_handle = &huart2;
    cfg.drone_id = 2;
    test_link[1] = AircraftCommRegister(&cfg);

    cfg.usart_handle = &huart3;
    cfg.drone_id = 3;
    test_link[2] = AircraftCommRegister(&cfg);

    cfg.usart_handle = &huart6;
    cfg.drone_id = 4;
    test_link[3] = AircraftCommRegister(&cfg);

    if (test_link[0] == NULL) LOGERROR("[aircraft] drone=1 register failed");
    if (test_link[1] == NULL) LOGERROR("[aircraft] drone=2 register failed");
    if (test_link[2] == NULL) LOGERROR("[aircraft] drone=3 register failed");
    if (test_link[3] == NULL) LOGERROR("[aircraft] drone=4 register failed");
}

void AircraftCommTestTask(void)
{
    static uint32_t last_send_ms;
    static uint16_t mission_id;

    uint32_t now = osKernelSysTick();
    if ((uint32_t)(now - last_send_ms) < TEST_SEND_PERIOD_MS)
        return;
    last_send_ms = now;

    mission_id++;

    Aircraft_MissionAssign_s ma = {0};
    ma.mission_id = mission_id;
    ma.target_pos = (mission_id & 1u) ? AIR_TARGET_B : AIR_TARGET_R;
    ma.target_part = AIR_PART_MIDDLE;
    ma.hit_count = 2;

    ma.drone_id = 1;
    if (AircraftCommSend(test_link[0], AIR_MSG_MISSION_ASSIGN, &ma, sizeof(ma)) != 0)
        LOGWARNING("[aircraft] drone=1 send busy");

    ma.drone_id = 2;
    if (AircraftCommSend(test_link[1], AIR_MSG_MISSION_ASSIGN, &ma, sizeof(ma)) != 0)
        LOGWARNING("[aircraft] drone=2 send busy");

    ma.drone_id = 3;
    if (AircraftCommSend(test_link[2], AIR_MSG_MISSION_ASSIGN, &ma, sizeof(ma)) != 0)
        LOGWARNING("[aircraft] drone=3 send busy");

    ma.drone_id = 4;
    if (AircraftCommSend(test_link[3], AIR_MSG_MISSION_ASSIGN, &ma, sizeof(ma)) != 0)
        LOGWARNING("[aircraft] drone=4 send busy");
}
