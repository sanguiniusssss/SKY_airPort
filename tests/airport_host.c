/* Compile production code with fake hardware, without exporting its static helpers. */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef int GPIO_TypeDef, GPIOInstance, HAL_StatusTypeDef;
typedef struct { int gState; } UART_HandleTypeDef;
typedef struct { struct { int16_t rocker_l1, rocker_l_, rocker_r_, rocker_r1; uint8_t switch_left; } rc; } RC_ctrl_t;
enum { TEMP, HAL_OK = 0, HAL_UART_STATE_READY = 0, SW0_Pin, SW1_Pin, SW2_Pin,
       SW3_Pin, SW4_Pin, SW5_Pin, SW6_Pin, SW7_Pin };
#define GPIOE NULL
#define RC_CH_VALUE_MAX 1684
#define RC_CH_VALUE_OFFSET 1024
#define switch_is_up(x) ((x)==1)
#define switch_is_down(x) ((x)==2)
#define switch_is_mid(x) ((x)==3)
#define __get_PRIMASK() 0u
#define __set_PRIMASK(x) ((void)(x))
#define __disable_irq() ((void)0)
#define __enable_irq() ((void)0)
static UART_HandleTypeDef huart1, huart2, huart3, huart5, huart6;
static int online, dma_error;
static uint32_t tick = 100;
static uint32_t HAL_GetTick(void) { return tick; }
static int RemoteControlIsOnline(void) { return online; }
RC_ctrl_t *RemoteControlInit(UART_HandleTypeDef *);
#include "../modules/aircraft_comm/aircraft_comm.c"
#include "../application/airport_cmd/airport_cmd.c"

static AirportAnalysis_t analysis;
static AirportConfig_t config = {.sortie_max_s=25};
static AirportRun_t run;
const AirportAnalysis_t *AirportDispatchGetAnalysis(void) { return &analysis; }
const AirportConfig_t *AirportDispatchGetConfig(void) { return &config; }
const AirportRun_t *AirportDispatchGetRun(void) { return &run; }
void AirportDispatchUpdate(uint32_t now) { assert(now == tick); }
void PadSwitchScan(void) {}
static PadSwitchInstance switches[4];
uint8_t PadSwitchIsActive(PadSwitchInstance *p) { return p->stable_active; }
uint8_t SubGetMessage(Subscriber_t *s, void *data) { (void)s; (void)data; return 1; }
uint8_t PubPushMessage(Publisher_t *p, void *data) { (void)p; (void)data; return 1; }
HAL_StatusTypeDef USARTSend(USARTInstance *s, uint8_t *b, uint16_t n, USART_TRANSFER_MODE mode)
{
    assert(s && b[0] == 0xa5 && n == 38 && mode == USART_TRANSFER_DMA);
    return dma_error;
}

static void receive(AircraftLinkInstance *link, uint8_t *data, uint16_t n)
{
    memcpy(link->usart->recv_buff, data, n);
    link->usart->last_recv_len = n;
    link_rx(link);
}

int main(void)
{
    RC_ctrl_t rc = {0};
    airport_rc = &rc;
    AirportDroneInit();
    for (int i = 0; i < 4; ++i) airport_pad_switch[i] = &switches[i];
    AirportCmdTask();
    assert(airport_control_mode == AIRPORT_CTRL_AUTO);
    online = 1;
    rc.rc.switch_left = 3;
    AirportCmdTask();
    rc.rc.rocker_l1 = 660;
    tick += 5;
    AirportCmdTask();
    assert(airport_target_degree[0] > 0);
    online = 0;
    AirportCmdTask();
    assert(airport_motor_cmd.stop && !airport_motor_cmd.disable);
    online = 1;
    AirportCmdTask();
    assert(airport_motor_cmd.stop);
    rc.rc.rocker_l1 = 0;
    AirportCmdTask();
    assert(airport_control_mode == AIRPORT_CTRL_MANUAL);
    airport_motor_feed.angle_deg[0] = 10;
    rc.rc.switch_left = 2;
    AirportCmdTask();
    assert(airport_motor_cmd.stop);
    airport_motor_feed.angle_deg[0] = 0;
    AirportCmdTask();
    assert(!airport_motor_cmd.stop);
    puts("PASS: auto without DT7, manual loss, neutral re-entry, home guard");

    USARTInstance port = {.usart_handle=&huart1, .recv_buff_size=96};
    AircraftLinkInstance link = {.usart=&port, .drone_id=1};
    uint8_t bytes[152];
    float fields[7] = {1, 12, 12500, 0, 1, 1, 2};
    uint16_t len;
    for (int i=0; i<4; ++i)
        get_protocol_send_data(AIRCRAFT_CMD_STATE, 0, fields, 7, bytes+i*38, &len);
    assert(len == 38);
    receive(&link, bytes, 37);
    receive(&link, bytes+37, 96);
    assert(link.stats.rx_ok_cnt == 3 && link.rx_stage_len == 19);
    receive(&link, bytes+133, 19);
    assert(link.stats.rx_ok_cnt == 4 && !link.rx_stage_len);
    puts("PASS: 37+96+19 bytes, four CRC-checked frames");

    aircraft_link[0] = &link;
    analysis.has_target = analysis.can_attack_now = true;
    AirportDrone_t *d = &airport_drone[0];
    pad_docked[0] = d->battery_valid = 1;
    d->last_rx_ms = tick;
    d->battery_mv = 12500;
    AirportAssignDrone(d, 0, 2);
    motor_state[0].busy = 1;
    AirportDriveMissions(tick);
    assert(!d->push_started);
    motor_state[0].busy = 0;
    tick += 501;
    AirportDriveMissions(tick);
    assert(!motor_state[0].busy && d->state == AIRPORT_DRONE_CHARGING);
    d->last_rx_ms = tick;
    d->battery_mv = 12450;
    AirportAssignDrone(d, 0, 2);
    AirportDriveMissions(tick);
    assert(!motor_state[0].busy && !d->mission_id);
    d->battery_mv = 12500;
    AirportAssignDrone(d, 0, 2);
    dma_error = 1;
    AirportDriveMissions(tick);
    assert(!motor_state[0].busy && !d->push_started);
    dma_error = 0;
    AirportDriveMissions(tick);
    assert(motor_state[0].busy && d->push_started);
    puts("PASS: queued disconnect, voltage drop, DMA failure and retry");

    airport_cmd_recv.work_mode = AIRPORT_MODE_STOP;
    airport_motor_feed.at_target[0] = 1;
    tick += 150;
    AirportCmdTask();
    assert(!motor_state[0].busy && airport_motor_cmd.stop && d->state != AIRPORT_DRONE_FLYING);
    airport_cmd_recv.work_mode = AIRPORT_MODE_AUTO;
    AirportCmdTask();
    analysis.has_target = false;
    pad_docked[0] = 0;
    d->state = AIRPORT_DRONE_FLYING;
    d->launched_ms = tick;
    tick += 35000;
    switches[0].stable_active = switches[3].stable_active = 1;
    airport_drone[3].state = AIRPORT_DRONE_LOST;
    AirportCmdTask();
    assert(pull_members[1] == 9 && motor_state[1].busy && !motor_state[2].busy);
    assert(d->state == AIRPORT_DRONE_HAULBACK && AirportWaveOut());
    switches[0].stable_active = switches[3].stable_active = 0;
    receive(&link, bytes, 38);
    airport_motor_feed.at_target[1] = 1;
    tick += 120;
    AirportCmdTask();
    assert(pad_docked[0] && pad_docked[3] && d->battery_valid);
    assert(motor_state[1].returning && !AirportCanPush(3));
    tick += 120;
    AirportCmdTask();
    assert(!motor_state[1].busy && !AirportWaveOut());
    puts("PASS: Q1+Q4 shared pull, landing before timeout, early contact, immediate return");

    analysis.has_target = true;
    AirportAssignDrone(d, 0, 1);
    dma_error = 1;
    AirportDriveMissions(tick);
    assert(d->tx_waiting);
    tick += AIRPORT_TX_TIMEOUT_MS;
    d->last_rx_ms = tick;
    AirportDriveMissions(tick);
    assert(tx_fault_mask == 1 && !AirportWaveOut() && !motor_state[0].busy);
    AirportUpdateCharging(tick);
    assert(!d->charge_reached_ms);
    tick += AIRPORT_TX_BACKOFF_MS;
    d->last_rx_ms = tick;
    AirportUpdateCharging(tick);
    assert(!tx_fault_mask && d->charge_reached_ms == tick);
    puts("PASS: initial TX failure releases wave and backs off");

    dma_error = 0;
    AirportAssignDrone(d, 0, 1);
    AirportDriveMissions(tick);
    assert(d->push_started);
    switches[0].stable_active = switches[3].stable_active = 1;
    pad_docked[3] = 0;
    airport_drone[3].state = AIRPORT_DRONE_FLYING;
    AirportCmdTask();
    assert(!motor_state[1].busy && d->departure == DEPART_WAIT_RELEASE);
    tick += 120;
    AirportCmdTask();
    assert(motor_state[0].returning && !d->launched_ms);
    tick += 12000;
    AirportCmdTask();
    assert(!motor_state[0].busy && !motor_state[1].busy && !AirportCanPush(0));
    switches[0].stable_active = 0;
    AirportCmdTask();
    assert(d->state == AIRPORT_DRONE_FLYING && d->launched_ms == tick);
    assert(pull_members[1] == 8);
    switches[0].stable_active = 1;
    AirportCmdTask();
    assert(d->state == AIRPORT_DRONE_HAULBACK && pull_members[1] == 8);
    switches[3].stable_active = 0;
    tick += 120;
    AirportCmdTask();
    tick += 120;
    AirportCmdTask();
    assert(pull_members[1] == 1);
    switches[0].stable_active = 0;
    tick += 120;
    AirportCmdTask();
    tick += 120;
    AirportCmdTask();
    assert(!motor_state[1].busy && pad_docked[0]);
    puts("PASS: long takeoff press, shared interlock, late landing gets next stroke");

    d->state = AIRPORT_DRONE_LOST;
    pad_docked[0] = 0;
    receive(&link, bytes, 38);
    AirportCmdTask();
    assert(pad_docked[0] && d->state == AIRPORT_DRONE_CHARGING && d->battery_valid);
    puts("PASS: fresh physical contact recovers LOST");
    for (int i = 0; i < 4; ++i)
    {
        airport_drone[i].state = AIRPORT_DRONE_FLYING;
        pad_docked[i] = 0;
        switches[i].stable_active = 1;
    }
    AirportCmdTask();
    assert(pull_members[1] == 9 && pull_members[2] == 6);
    assert(!AirportCanPush(1) && !AirportCanPush(3));
    for (int i = 0; i < 4; ++i) switches[i].stable_active = 0;
    airport_motor_feed.at_target[2] = 1;
    tick += 120;
    AirportCmdTask();
    assert(motor_state[1].returning && motor_state[2].returning);
    tick += 120;
    AirportCmdTask();
    for (int i = 0; i < 4; ++i) assert(pad_docked[i] && AirportCanPush(i));
    puts("PASS: simultaneous M1/M2 recovery covers all four pads");
    airport_motor_feed.at_target[0] = 0;
    AirportMotorStart(0, 1, 1, 0, tick);
    tick += AIRPORT_MOTOR_TIMEOUT_MS;
    AirportCmdTask();
    assert(airport_motor_cmd.stop && airport_motor_cmd.fault_mask == 1);
    rc.rc.switch_left = 1;
    AirportCmdTask();
    assert(airport_motor_cmd.disable);
    rc.rc.switch_left = 2;
    AirportCmdTask();
    assert(airport_motor_cmd.stop && AirportFaultMask() == 1);
    puts("PASS: STOP precedence, timeout latch, no restart on mode switch");
}
