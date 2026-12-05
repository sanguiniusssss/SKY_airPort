/**
 * @file aircraft_comm_test.c
 * @brief 临时通信测试应用: 注册 4 条链路, 每 2s 下发固定 MissionAssign, 轮询打印回包.
 *        协议为框架视觉/上位机 Seasky 帧(无 ACK). 由 AIRCRAFT_COMM_TEST 宏控制.
 */
#include "aircraft_comm_test.h"

#include "aircraft_comm.h"
#include "usart.h"
#include "bsp_log.h"
#include "cmsis_os.h"

#define TEST_SEND_PERIOD_MS 2000u

static AircraftLink *test_link[AIRCRAFT_LINK_CNT];

static void poll_messages(AircraftLink *link)
{
    AircraftMsg_s m;

    if (AircraftCommGetStatus(link, &m))
        LOGINFO("[aircraft] drone=%u status state=%u battery=%u%% mv=%u mission=%u",
                m.drone_id, m.state, m.battery_pct, m.battery_mv, m.mission_id);

    if (AircraftCommGetReport(link, &m))
        LOGINFO("[aircraft] drone=%u report mission=%u result=%u hits=%u abort=%u batt=%u%%",
                m.drone_id, m.mission_id, m.result, m.hits_done, m.abort_reason, m.battery_end_pct);

    if (AircraftCommGetAck(link, &m))
        LOGINFO("[aircraft] drone=%u mission_ack id=%u accepted=%u reason=%u",
                m.drone_id, m.mission_id, m.accepted, m.reason);
}

void AircraftCommTestInit(void)
{
    test_link[0] = AircraftCommRegister(&huart1, 1);
    test_link[1] = AircraftCommRegister(&huart2, 2);
    test_link[2] = AircraftCommRegister(&huart3, 3);
    test_link[3] = AircraftCommRegister(&huart6, 4);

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
    if ((uint32_t)(now - last_send_ms) >= TEST_SEND_PERIOD_MS)
    {
        last_send_ms = now;
        mission_id++;

        AircraftMsg_s ma = {0};
        ma.cmd = AIR_CMD_MISSION_ASSIGN;
        ma.mission_id = mission_id;
        ma.target_pos = (mission_id & 1u) ? AIR_TARGET_B : AIR_TARGET_R;
        ma.target_part = AIR_PART_MIDDLE;
        ma.hit_count = 2;

        ma.drone_id = 1;
        if (AircraftCommSend(test_link[0], &ma) != 0)
            LOGWARNING("[aircraft] drone=1 send busy");

        ma.drone_id = 2;
        if (AircraftCommSend(test_link[1], &ma) != 0)
            LOGWARNING("[aircraft] drone=2 send busy");

        ma.drone_id = 3;
        if (AircraftCommSend(test_link[2], &ma) != 0)
            LOGWARNING("[aircraft] drone=3 send busy");

        ma.drone_id = 4;
        if (AircraftCommSend(test_link[3], &ma) != 0)
            LOGWARNING("[aircraft] drone=4 send busy");
    }

    poll_messages(test_link[0]);
    poll_messages(test_link[1]);
    poll_messages(test_link[2]);
    poll_messages(test_link[3]);
}
