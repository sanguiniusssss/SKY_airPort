/**
 * @file aircraft_comm_test.c
 * @brief 临时通信测试应用: 注册 4 条链路, 每 2s 下发统一数据包任务, 轮询打印回包.
 *        协议为框架视觉/上位机 Seasky 帧(单包, 无 ACK). 由 AIRCRAFT_COMM_TEST 宏控制.
 */
#include "aircraft_comm_test.h"

#include "aircraft_comm.h"
#include "usart.h"
#include "bsp_log.h"
#include "cmsis_os.h"

#define TEST_SEND_PERIOD_MS 2000u

static AircraftLinkInstance *test_link[AIRCRAFT_LINK_CNT];

static void poll_message(AircraftLinkInstance *link_instance)
{
    AircraftMessage_s message;
    if (AircraftCommGetMessage(link_instance, &message))
        LOGINFO("[aircraft] drone=%u mv=%u mission=%u result=%u",
                message.drone_id, message.battery_mv, message.mission_id, message.result);
}

static void send_mission(AircraftLinkInstance *link_instance, uint8_t drone_id, uint16_t mission_id)
{
    AircraftMessage_s mission = {0};
    mission.drone_id    = drone_id;
    mission.mission_id  = mission_id;
    mission.target_pos  = (mission_id & 1u) ? AIR_TARGET_B : AIR_TARGET_R;
    mission.target_part = AIR_PART_MIDDLE;
    mission.hit_count   = 2;
    if (AircraftCommSend(link_instance, &mission) != 0)
        LOGWARNING("[aircraft] drone=%u send busy", drone_id);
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

    uint32_t now_ms = osKernelSysTick();
    if ((uint32_t)(now_ms - last_send_ms) >= TEST_SEND_PERIOD_MS)
    {
        last_send_ms = now_ms;
        mission_id++;
        send_mission(test_link[0], 1, mission_id);
        send_mission(test_link[1], 2, mission_id);
        send_mission(test_link[2], 3, mission_id);
        send_mission(test_link[3], 4, mission_id);
    }

    poll_message(test_link[0]);
    poll_message(test_link[1]);
    poll_message(test_link[2]);
    poll_message(test_link[3]);
}
