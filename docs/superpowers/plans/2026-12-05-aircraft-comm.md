# 机场 ↔ 4 架无人机串口通信 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在 SKY_airPort 工程内实现 4 路可靠的机库-无人机串口链路（5 条业务消息 + 通用 ACK），并用 PC 模拟器完成回环验证。

**Architecture:** `aircraft_protocol` 是无硬件依赖的纯编解码层（帧/CRC/流式解析器）；`aircraft_comm` 是链路层，为每条 UART 维护环形接收缓冲、停等发送队列、ACK/重传、去重与在线状态；临时测试应用负责注册 4 条链路并周期下发固定任务。v1 不接入 `airport_cmd`。

**Tech Stack:** C（arm-none-eabi-gcc 13.3，`-Werror`）、HNU framework BSP（`bsp_usart`）、FreeRTOS/CMSIS-RTOS v1、Python 3（pyserial）、host gcc 15.2（协议层单测）。

**Spec:** `docs/superpowers/specs/2026-12-05-aircraft-comm-design.md`

## Global Constraints

- 物理层：115200 8N1，无流控，3.3V TTL 全双工，共地。
- UART：Drone1=USART1、Drone2=USART2、Drone3=USART3、Drone4=USART6；裁判=UART4；调试=UART5。
- 帧：`SOF=0xA5 | version=0x01 | msg_type(u8) | seq(u16 LE) | len(u16 LE) | payload | CRC16(u16 LE)`；CRC-16/CCITT-FALSE（poly 0x1021，init 0xFFFF），覆盖 `version..payload`。
- 上限：payload ≤ 96 B，整帧 ≤ 105 B；结构体 `#pragma pack(1)`，多字节小端。
- 仅 5 条业务消息：0x01 DroneStatus、0x02 MissionReport、0x03 MissionAck、0x81 MissionAssign、0x82 PushOutCmd；另有 0x00 通用 ACK（不再被 ACK）。
- 所有业务消息都要求 ACK；ACK 超时 100 ms；初始 + 最多 3 次重传；链路上 3000 ms 无合法帧判 OFFLINE。
- 链路任务周期 5 ms（200 Hz）；RX 环形缓冲 512 B/链路；TX 队列 8 帧/链路。
- 模块层禁止直接调用 HAL；中断回调只做拷贝，禁止日志、解析、阻塞。
- 不得使用 `USARTIsReady()`（现有实现有 bug）；发送节流用 `tx_free_at`。
- 测试宏 `AIRCRAFT_COMM_TEST` 默认 1；验证完成后置 0。
- 本阶段不修改 `airport_cmd`、不动决策逻辑。

## Review Focus

1. **半帧/粘帧/多帧**：一次 UART 回调可能只给半帧或一次给多帧；解析器必须按字节重同步，不能假设“一回调一帧”。（Task 1 测试：`test_resync`、`test_two_frames_in_one_feed`）
2. **在途数据帧与 ACK 共用 TX**：等待 ACK 的数据帧必须保留原字节用于重传，不能与 ACK 帧共用同一缓冲。（Task 3 实现约束。）
3. **重复 seq**：对端因 ACK 丢失重传同一帧时必须只交付一次，但仍要回 ACK。（Task 3 去重；Task 6 `--dup` 场景。）
4. **静默/恢复**：3 s 无合法帧要转 OFFLINE、清空在途与队列；恢复后重新 ONLINE，不能残留旧帧。（Task 2 超时；Task 6 `--silent` 场景。）
5. **非法长度/版本**：不得越界或卡死，丢 1 字节重同步。（Task 1 测试：`test_bad_version`、`test_bad_crc`。）

---

### Task 1: 协议层（常量/枚举/结构体/CRC/编解码/流式解析器）

**Files:**
- Create: `modules/aircraft_comm/aircraft_protocol.h`
- Create: `modules/aircraft_comm/aircraft_protocol.c`
- Create: `tests/host/test_aircraft_protocol.c`

**Interfaces:**
- Produces:
```c
uint16_t AircraftCrc16(const uint8_t *data, uint16_t len);
uint16_t AircraftProtocolEncode(uint8_t *out, uint8_t type, uint16_t seq,
                                const void *payload, uint16_t len); /* 返回整帧长度, 失败 0 */

typedef void (*AircraftFrameCallback_t)(void *ctx, uint8_t type, uint16_t seq,
                                        const uint8_t *payload, uint16_t len);
typedef struct {
    uint8_t  buf[AIR_MAX_FRAME];
    uint16_t idx;
    AircraftFrameCallback_t cb;
    void *ctx;
} AircraftFrameParser_t;

void AircraftParserInit(AircraftFrameParser_t *p, AircraftFrameCallback_t cb, void *ctx);
void AircraftParserFeedByte(AircraftFrameParser_t *p, uint8_t byte);
void AircraftParserFeed(AircraftFrameParser_t *p, const uint8_t *data, uint16_t len);
```
- 常量：`AIR_FRAME_SOF=0xA5`、`AIR_PROTOCOL_VERSION=0x01`、`AIR_HEADER_LEN=7`、`AIR_CRC_LEN=2`、`AIR_MAX_PAYLOAD=96`、`AIR_MAX_FRAME=105`。
- 枚举：`AircraftMsgType_e`、`AircraftDroneState_e`、`AircraftMissionResult_e`、`AircraftTargetPos_e`、`AircraftTargetPart_e`、`AircraftAbortReason_e`、`AircraftAckResult_e`（取值见 spec §6.2）。
- 结构体：`Aircraft_DroneStatus_s(7)`、`Aircraft_MissionReport_s(7)`、`Aircraft_MissionAck_s(5)`、`Aircraft_MissionAssign_s(6)`、`Aircraft_PushOutCmd_s(3)`、`Aircraft_Ack_s(5)`（字段见 spec §6.3），并在头文件中用 `_Static_assert` 校验长度。

- [ ] **Step 1: 写失败的 host 测试**

`tests/host/test_aircraft_protocol.c`：
```c
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "aircraft_protocol.h"

static int failures;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); failures++; } } while (0)

static const uint8_t MA_BODY[] = {0x01,0x81,0x01,0x00,0x06,0x00,0x34,0x12,0x01,0x01,0x01,0x02};
static const uint8_t MA_FRAME[] = {0xA5,0x01,0x81,0x01,0x00,0x06,0x00,0x34,0x12,0x01,0x01,0x01,0x02,0xE2,0x02};

static void test_crc_vector(void) {
    CHECK(AircraftCrc16(MA_BODY, sizeof MA_BODY) == 0x02E2);
}

static void test_struct_sizes(void) {
    CHECK(sizeof(Aircraft_DroneStatus_s) == 7);
    CHECK(sizeof(Aircraft_MissionReport_s) == 7);
    CHECK(sizeof(Aircraft_MissionAck_s) == 5);
    CHECK(sizeof(Aircraft_MissionAssign_s) == 6);
    CHECK(sizeof(Aircraft_PushOutCmd_s) == 3);
    CHECK(sizeof(Aircraft_Ack_s) == 5);
}

static void test_encode_mission_assign(void) {
    Aircraft_MissionAssign_s ma = {0};
    ma.mission_id = 0x1234; ma.drone_id = 1;
    ma.target_pos = AIR_TARGET_B; ma.target_part = AIR_PART_MIDDLE; ma.hit_count = 2;
    uint8_t out[AIR_MAX_FRAME];
    uint16_t n = AircraftProtocolEncode(out, AIR_MSG_MISSION_ASSIGN, 1, &ma, sizeof ma);
    CHECK(n == sizeof MA_FRAME);
    CHECK(memcmp(out, MA_FRAME, sizeof MA_FRAME) == 0);
}

typedef struct { int count; uint8_t type; uint16_t seq; uint8_t payload[AIR_MAX_PAYLOAD]; uint16_t len; } Capture;
static void on_frame(void *ctx, uint8_t type, uint16_t seq, const uint8_t *payload, uint16_t len) {
    Capture *c = (Capture *)ctx;
    c->count++; c->type = type; c->seq = seq; c->len = len;
    if (len <= AIR_MAX_PAYLOAD) memcpy(c->payload, payload, len);
}
static void feed(AircraftFrameParser_t *p, const uint8_t *d, uint16_t n) { AircraftParserFeed(p, d, n); }

static void test_parser_single_frame(void) {
    AircraftFrameParser_t p; Capture c = {0};
    AircraftParserInit(&p, on_frame, &c);
    feed(&p, MA_FRAME, sizeof MA_FRAME);
    CHECK(c.count == 1); CHECK(c.type == AIR_MSG_MISSION_ASSIGN); CHECK(c.seq == 1);
    CHECK(c.len == 6); CHECK(memcmp(c.payload, &MA_FRAME[7], 6) == 0);
}
static void test_bad_crc(void) {
    uint8_t bad[sizeof MA_FRAME]; memcpy(bad, MA_FRAME, sizeof bad); bad[sizeof bad - 1] ^= 0xFF;
    AircraftFrameParser_t p; Capture c = {0};
    AircraftParserInit(&p, on_frame, &c);
    feed(&p, bad, sizeof bad);
    CHECK(c.count == 0);
}
static void test_bad_version(void) {
    uint8_t bad[sizeof MA_FRAME]; memcpy(bad, MA_FRAME, sizeof bad); bad[1] = 0x02;
    AircraftFrameParser_t p; Capture c = {0};
    AircraftParserInit(&p, on_frame, &c);
    feed(&p, bad, sizeof bad);
    CHECK(c.count == 0);
}
static void test_resync(void) {
    const uint8_t junk[] = {0x00,0x11,0xA5,0x00};
    AircraftFrameParser_t p; Capture c = {0};
    AircraftParserInit(&p, on_frame, &c);
    feed(&p, junk, sizeof junk);
    feed(&p, MA_FRAME, sizeof MA_FRAME);
    CHECK(c.count == 1); CHECK(c.type == AIR_MSG_MISSION_ASSIGN);
}
static void test_two_frames_in_one_feed(void) {
    uint8_t both[2 * sizeof MA_FRAME];
    memcpy(both, MA_FRAME, sizeof MA_FRAME);
    memcpy(both + sizeof MA_FRAME, MA_FRAME, sizeof MA_FRAME);
    AircraftFrameParser_t p; Capture c = {0};
    AircraftParserInit(&p, on_frame, &c);
    feed(&p, both, sizeof both);
    CHECK(c.count == 2);
}

int main(void) {
    test_crc_vector(); test_struct_sizes(); test_encode_mission_assign();
    test_parser_single_frame(); test_bad_crc(); test_bad_version();
    test_resync(); test_two_frames_in_one_feed();
    if (failures) { printf("%d failure(s)\n", failures); return 1; }
    printf("all aircraft_protocol tests passed\n");
    return 0;
}
```

- [ ] **Step 2: 运行测试确认失败**

```bash
mkdir -p build_host
gcc -std=c11 -Wall -Wextra -Werror -Imodules/aircraft_comm \
    tests/host/test_aircraft_protocol.c modules/aircraft_comm/aircraft_protocol.c \
    -o build_host/test_aircraft_protocol.exe
./build_host/test_aircraft_protocol.exe
```
Expected: 编译失败（`aircraft_protocol.h` 不存在）。

- [ ] **Step 3: 实现 `aircraft_protocol.h` / `aircraft_protocol.c`**

头文件：只包含 `<stdint.h>`；放常量、枚举、`#pragma pack(1)` 结构体、`_Static_assert`、上述 API 声明。

CRC 实现（spec §5）：
```c
uint16_t AircraftCrc16(const uint8_t *data, uint16_t len) {
    uint16_t crc = 0xFFFF;
    while (len--) {
        crc ^= (uint16_t)(*data++) << 8;
        for (uint8_t i = 0; i < 8; i++)
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
    }
    return crc;
}
```

编码：填 7 字节头 → 拷贝 payload → CRC 覆盖 `out[1..(6+len)]` → 追加 2 字节 CRC → 返回 `9+len`。

解析器（核心算法，按字节喂入）：
```c
static void parser_shift(AircraftFrameParser_t *p, uint16_t n) {
    if (n >= p->idx) { p->idx = 0; return; }
    memmove(p->buf, p->buf + n, p->idx - n);
    p->idx -= n;
}
void AircraftParserFeedByte(AircraftFrameParser_t *p, uint8_t byte) {
    if (p->idx >= AIR_MAX_FRAME) parser_shift(p, 1);   /* 防御: 理论上不会满 */
    p->buf[p->idx++] = byte;
    for (;;) {
        if (p->idx == 0) return;
        if (p->buf[0] != AIR_FRAME_SOF) { parser_shift(p, 1); continue; }
        if (p->idx < AIR_HEADER_LEN) return;
        if (p->buf[1] != AIR_PROTOCOL_VERSION) { parser_shift(p, 1); continue; }
        uint16_t plen = (uint16_t)p->buf[5] | ((uint16_t)p->buf[6] << 8);
        if (plen > AIR_MAX_PAYLOAD) { parser_shift(p, 1); continue; }
        uint16_t need = (uint16_t)(AIR_HEADER_LEN + plen + AIR_CRC_LEN);
        if (p->idx < need) return;
        uint16_t crc_rx = (uint16_t)p->buf[need - 2] | ((uint16_t)p->buf[need - 1] << 8);
        if (AircraftCrc16(&p->buf[1], (uint16_t)(6 + plen)) != crc_rx) { parser_shift(p, 1); continue; }
        uint16_t seq = (uint16_t)p->buf[3] | ((uint16_t)p->buf[4] << 8);
        if (p->cb) p->cb(p->ctx, p->buf[2], seq, &p->buf[7], plen);
        parser_shift(p, need);
    }
}
```
`AircraftParserFeed` 对每个字节调用 `AircraftParserFeedByte`。

- [ ] **Step 4: 运行测试确认通过**

同 Step 2 命令。Expected: `all aircraft_protocol tests passed`。

- [ ] **Step 5: 提交**

```bash
git add modules/aircraft_comm/aircraft_protocol.h modules/aircraft_comm/aircraft_protocol.c tests/host/test_aircraft_protocol.c
git commit -m "feat(aircraft): pure protocol codec with CRC16 and streaming parser"
```

---

### Task 2: 链路层接收/注册/在线状态

**Files:**
- Create: `modules/aircraft_comm/aircraft_comm.h`
- Create: `modules/aircraft_comm/aircraft_comm.c`
- Modify: `Makefile`（`C_SOURCES` 增加两个 .c；`C_INCLUDES` 增加 `-Imodules/aircraft_comm`）

**Interfaces:**
- Consumes: Task 1 的全部类型与函数。
- Produces:
```c
typedef struct AircraftLink AircraftLink;
typedef struct {
    UART_HandleTypeDef *usart_handle;
    uint8_t drone_id;
    void (*on_drone_status)(AircraftLink *, const Aircraft_DroneStatus_s *);
    void (*on_mission_report)(AircraftLink *, const Aircraft_MissionReport_s *);
    void (*on_mission_ack)(AircraftLink *, const Aircraft_MissionAck_s *);
    void (*on_tx_fail)(AircraftLink *, uint8_t type, uint16_t seq, uint8_t reason);
    void (*on_link_change)(AircraftLink *, uint8_t online);
} AircraftComm_Config_s;

typedef struct {
    uint32_t rx_ok, crc_err, frame_err, ack_timeout, tx_fail, retransmit, rx_overrun;
} AircraftLinkStats_s;

AircraftLink *AircraftCommRegister(const AircraftComm_Config_s *cfg);
void AircraftCommTask(void);
void AircraftCommGetStats(const AircraftLink *link, AircraftLinkStats_s *out);
```
- 常量：`AIRCRAFT_LINK_CNT=4`、`AIRCRAFT_RX_RING_SIZE=512`、`AIRCRAFT_TX_QUEUE_DEPTH=8`、`AIRCRAFT_ACK_TIMEOUT_MS=100`、`AIRCRAFT_MAX_RETRIES=3`、`AIRCRAFT_LINK_TIMEOUT_MS=3000`、`AIRCRAFT_RX_BUFF_SIZE=128`。

- [ ] **Step 1: Makefile 接入并确认当前可编译**

在 `Makefile` 的 `C_SOURCES` 末尾附近加入：
```make
modules/aircraft_comm/aircraft_protocol.c \
modules/aircraft_comm/aircraft_comm.c \
```
在 `C_INCLUDES` 中加入 `-Imodules/aircraft_comm`。
先只创建空的 `aircraft_comm.c`（含 `#include "aircraft_comm.h"`）和头文件骨架，运行：
```bash
mingw32-make -j8
```
Expected: 0 errors（骨架阶段）。

- [ ] **Step 2: 实现链路实例、RX 环形缓冲、注册与 4 个薄回调**

要实现的内部结构（放在 `aircraft_comm.c`）：
```c
struct AircraftLink {
    USARTInstance *usart;
    AircraftComm_Config_s cfg;
    AircraftFrameParser_t parser;

    uint8_t  rx_ring[AIRCRAFT_RX_RING_SIZE];
    volatile uint16_t rx_head, rx_tail;       /* ISR 写 head, 任务写 tail */

    /* TX 字段在 Task 3 使用, 此处先定义 */
    struct { uint8_t frame[AIR_MAX_FRAME]; uint16_t len; uint8_t type; uint16_t seq;
             uint8_t retries; uint8_t inflight_sent; uint32_t deadline_ms; } tx_queue[AIRCRAFT_TX_QUEUE_DEPTH];
    uint8_t  tx_head, tx_tail, tx_count;
    uint32_t tx_free_at_ms;
    struct { uint8_t frame[16]; uint16_t len; } ack_queue[4];
    uint8_t  ack_head, ack_tail, ack_count;

    uint16_t tx_seq;
    uint16_t last_rx_seq;
    uint8_t  have_last_rx;
    uint32_t last_rx_ms;
    uint8_t  online;
    AircraftLinkStats_s stats;
};
static AircraftLink g_links[AIRCRAFT_LINK_CNT];
static uint8_t g_link_count;
```

- `AircraftCommRegister(cfg)`：按下标取 `g_links[g_link_count]`，保存 cfg，初始化 parser（`AircraftParserInit(&link->parser, on_frame, link)`），然后：
```c
USART_Init_Config_s u = {
    .recv_buff_size = AIRCRAFT_RX_BUFF_SIZE,
    .Init_Choice = USART_INIT_NORMAL,
    .usart_handle = cfg->usart_handle,
    .module_callback = rx_cb_table[g_link_count],
};
link->usart = USARTRegister(&u);
```
- 4 个薄回调：
```c
static void rx_cb_0(void) { link_capture(&g_links[0]); }
static void rx_cb_1(void) { link_capture(&g_links[1]); }
static void rx_cb_2(void) { link_capture(&g_links[2]); }
static void rx_cb_3(void) { link_capture(&g_links[3]); }
static usart_module_callback rx_cb_table[4] = { rx_cb_0, rx_cb_1, rx_cb_2, rx_cb_3 };
```
- `link_capture`（ISR 上下文）：读取 `link->usart->last_recv_len`，逐字节入环；环满则丢弃并 `stats.rx_overrun++`。**不得调用日志或解析。**
- `AircraftCommTask()`：对每个已注册链路，从环形缓冲取字节喂 `AircraftParserFeedByte`；若收到合法帧则 `last_rx_ms = osKernelSysTick()`，若原为 OFFLINE 则置 ONLINE 并回调；若 `now - last_rx_ms > 3000` 且 ONLINE，则置 OFFLINE、清空 TX/ACK 队列（Task 3 字段）并回调。`now` 使用 `osKernelSysTick()`（包含 `cmsis_os.h`）。
- `on_frame(ctx,type,seq,payload,len)`：`link->stats.rx_ok++`；长度必须与该类型结构体大小一致，否则 `stats.frame_err++` 并返回；本任务只做长度校验、计数与在线状态刷新；业务分发与 ACK 在 Task 3 实现。
- `AircraftCommGetStats`：拷贝结构体。

- [ ] **Step 3: 编译验证**

```bash
mingw32-make -j8 2>&1 | tail -5
```
Expected: 0 errors；最后打印 `FLASH / RAM` 用量。

- [ ] **Step 4: 提交**

```bash
git add modules/aircraft_comm/aircraft_comm.h modules/aircraft_comm/aircraft_comm.c Makefile
git commit -m "feat(aircraft): link registry, RX ring and online state"
```

---

### Task 3: 链路层发送/ACK/重传/去重

**Files:**
- Modify: `modules/aircraft_comm/aircraft_comm.c`

**Interfaces:**
- Consumes: Task 2 的 `AircraftLink`、`on_frame`、队列字段。
- Produces:
```c
uint8_t AircraftCommSend(AircraftLink *link, uint8_t type, const void *payload, uint16_t len);
```
（在 `aircraft_comm.h` 中声明；返回 0 成功，1 表示参数错误/队列满。）

- [ ] **Step 1: 实现入队与发送**

- `AircraftCommSend`：校验 `link`、`len<=96`、`tx_count<8`；在 `tx_queue[tx_tail]` 中直接 `AircraftProtocolEncode(frame, type, link->tx_seq++, payload, len)` 并记录 `len/type/seq/retries=0`；推进 `tx_tail`、`tx_count`；返回 0。
- `tx_tick(link, now)`（在 `AircraftCommTask` 中调用）：
  - 若 `now < link->tx_free_at_ms` 直接返回；
  - **优先发送 ACK**：若 `ack_count>0`，用 `USARTSend(link->usart, ack_queue[ack_head].frame, ack_queue[ack_head].len, USART_TRANSFER_DMA)`，更新 `tx_free_at_ms = now + len*10*1000/115200 + 1`，出队，返回；
  - 若 `tx_count>0`：头部为在途帧。若 `retries==0 且未发送过`（用一个 `uint8_t inflight_sent` 标记）→ 发送并置 `deadline_ms = now + 100`；若已发送且 `now >= deadline_ms`：
    - `retries < 3` → 重发同一 `frame`，`retries++`，`stats.retransmit++`，`deadline_ms = now + 100`；
    - 否则 → 出队，`stats.tx_fail++`，调用 `cfg.on_tx_fail(type, seq, reason=0)`。
  - 发送后 `tx_free_at_ms = now + len*10*1000/115200 + 1`。
- 在途帧的字节必须在 ACK 前**保持不变**；ACK 帧只用 `ack_queue` 自己的缓冲（Review Focus #2）。

- [ ] **Step 2: 实现接收侧 ACK/去重/分发**

在 `on_frame` 中：
- 若 `type == AIR_MSG_ACK`：解析 `Aircraft_Ack_s`；若与 `tx_queue[tx_head]` 的 `type/seq` 匹配：`result==OK` → 出队、清在途标记；`REJECT` → 出队并 `on_tx_fail(reason)`。迟到的 ACK 忽略。
- 否则：
  - 若 `have_last_rx && seq == last_rx_seq` → 只回 ACK（不交付），`stats.rx_ok` 不增加；
  - 否则更新 `last_rx_seq/have_last_rx`，按 `type` 调用对应业务回调（DroneStatus/MissionReport/MissionAck），再构造 ACK 入 `ack_queue`（`acked_type/acked_seq/result=OK/reason=0`，帧 `seq` 填被确认帧的 seq）。
  - 未知 `type` → 回 `ACK(REJECT, reason=4)` 并 `stats.frame_err++`。
- 队列满时 ACK 覆盖最旧项（保证不会因为 ACK 丢失导致对端无限重传）。

- [ ] **Step 3: 编译验证**

```bash
mingw32-make -j8 2>&1 | tail -5
```
Expected: 0 errors。

- [ ] **Step 4: 静态检查（对照 Review Focus）**

- 在途数据帧的 `frame[]` 与 `ack_queue` 独立；ACK 不写 `tx_queue`。
- 重传使用同一 seq 与同一 `frame[]`。
- 去重分支只回 ACK、不调用业务回调。
- OFF/LINK 超时时同时清空 `tx_queue` 与 `ack_queue`、复位 `inflight` 标记。

- [ ] **Step 5: 提交**

```bash
git add modules/aircraft_comm/aircraft_comm.c modules/aircraft_comm/aircraft_comm.h
git commit -m "feat(aircraft): reliable stop-and-wait TX with ACK, retry and dedupe"
```

---

### Task 4: 临时测试应用与 robot.c 接入

**Files:**
- Create: `application/aircraft_comm_test/aircraft_comm_test.h`
- Create: `application/aircraft_comm_test/aircraft_comm_test.c`
- Modify: `application/robot.c`
- Modify: `Makefile`（源文件 + `-Iapplication/aircraft_comm_test`）

**Interfaces:**
- Consumes: `AircraftCommRegister/AircraftCommSend/AircraftCommTask`、5 个消息结构体、`huart1/2/3/6`。
- Produces:
```c
void AircraftCommTestInit(void);
void AircraftCommTestTask(void);   /* 200 Hz 调用 */
```

- [ ] **Step 1: 实现测试应用**

`aircraft_comm_test.h`：
```c
#ifndef AIRCRAFT_COMM_TEST_H
#define AIRCRAFT_COMM_TEST_H
#ifndef AIRCRAFT_COMM_TEST
#define AIRCRAFT_COMM_TEST 1       /* 验证完成后改为 0 */
#endif
void AircraftCommTestInit(void);
void AircraftCommTestTask(void);
#endif
```

`aircraft_comm_test.c`（include `aircraft_comm.h`、`aircraft_comm_test.h`、`usart.h`、`bsp_log.h`、`cmsis_os.h`）：
- `AircraftCommTestInit()`：为 `huart1/2/3/6` 各构造 `AircraftComm_Config_s`（drone_id 1..4），回调用 `LOGINFO` 打印字段；调用 `AircraftCommRegister` 四次。
- `AircraftCommTestTask()`：记录上次发送时刻，每 2000 ms 向 4 条链路各发一帧 `MissionAssign`：
  `mission_id` 自增、`drone_id` 1..4、`target_pos` 交替 R/B、`target_part=AIR_PART_MIDDLE`、`hit_count=2`；发送失败（返回非 0）则 `LOGWARNING`。
- 回调用 `LOGINFO("[aircraft] drone=%u ...")` 输出电量/结果/ack 等。

- [ ] **Step 2: 接入 robot.c（仅宏开启时）**

- 文件顶部 include：`#include "aircraft_comm.h"`、`#include "aircraft_comm_test.h"`。
- `RobotInit()` 的机场分支里，在 `AirportDecisionInit()` 之后：
```c
#if AIRCRAFT_COMM_TEST
    AircraftCommTestInit();
#endif
```
- `StartAirportTask()` 循环内，在 `AirportDecisionTask()` 之后：
```c
#if AIRCRAFT_COMM_TEST
        AircraftCommTask();
        AircraftCommTestTask();
#endif
```

- [ ] **Step 3: Makefile 与编译**

在 `C_SOURCES` 增加 `application/aircraft_comm_test/aircraft_comm_test.c`；`C_INCLUDES` 增加 `-Iapplication/aircraft_comm_test`。
```bash
mingw32-make -j8 2>&1 | tail -5
```
Expected: 0 errors。

- [ ] **Step 4: 提交**

```bash
git add application/aircraft_comm_test application/robot.c Makefile
git commit -m "feat(aircraft): temporary 4-link comm test app wired into airport task"
```

---

### Task 5: PC 模拟器（电脑充当小飞机）

**Files:**
- Create: `tools/aircraft_sim.py`

**Interfaces:**
- 独立脚本；实现与固件一致的帧/CRC/消息结构；`--self-test` 可无串口运行。

- [ ] **Step 1: 实现协议与自检**

脚本内部：
- `crc16(data)`：CRC-16/CCITT-FALSE；
- `encode(type, seq, payload)` / `decode(frame)`；
- `--self-test` 校验 spec §6.4 两个向量：
```python
MA = bytes.fromhex("A5 01 81 01 00 06 00 34 12 01 01 01 02 E2 02")
DS = bytes.fromhex("A5 01 01 01 00 07 00 01 02 5A E0 2E 00 00 68 7E")
```
  - `encode(0x81, 1, bytes.fromhex("34 12 01 01 01 02")) == MA`
  - `encode(0x01, 1, bytes.fromhex("01 02 5A E0 2E 00 00")) == DS`
  - `decode(MA)` 得到 type=0x81、seq=1、payload 一致。

- [ ] **Step 2: CLI 与行为**

```bash
python tools/aircraft_sim.py --self-test
python tools/aircraft_sim.py --port COM7 --drone-id 1
python tools/aircraft_sim.py --ports COM7,COM8,COM9,COM10 --ids 1,2,3,4
```
- 依赖 `pyserial`（`pip install pyserial`）；打开串口（115200 8N1）；每 1 s 发送 `DroneStatus`（state=CHARGING，电量可按 `--battery` 设定）。
- 收到需要 ACK 的帧 → 回 `ACK(OK)`；打印 `MissionAssign/PushOutCmd` 字段。
- 键盘 `r` → 发送 `MissionReport`，每 200 ms 重发直到收到 ACK。
- 异常注入：`--drop-ack`、`--dup`、`--crc-error`、`--silent N`。
- 后台读线程 + 主线程发送/键盘，Ctrl+C 退出。

- [ ] **Step 3: 运行自检**

```bash
python tools/aircraft_sim.py --self-test
```
Expected: 打印两个向量 CHECK OK 并退出码 0。

- [ ] **Step 4: 提交**

```bash
git add tools/aircraft_sim.py
git commit -m "feat(aircraft): PC drone simulator with fault injection and self-test"
```

---

### Task 6: 回环联调（硬件）

**Files:** 无代码改动；记录结果到 `docs/superpowers/plans/2026-12-05-aircraft-comm.md` 末尾或单独日志。

**前置:** 用户烧录最新固件（`mingw32-make download_dap`）；USB-TTL 接 USART1（PB6=对端 RX、PB7=对端 TX、GND 共地），115200 8N1。

- [ ] **Step 1: 单路正常链路**

```bash
python tools/aircraft_sim.py --port COMx --drone-id 1
```
Expected（调试口/USB CDC 日志）：
- 每 2 s 出现 `MissionAssign` 发送记录；
- 模拟器收到 `MissionAssign` 并回 `MissionAck`；
- 固件打印 `drone=1 ... mission_ack accepted=1`；
- 模拟器 1 Hz `DroneStatus` 被固件接收并打印电量。

- [ ] **Step 2: 丢 ACK → 重传**

```bash
python tools/aircraft_sim.py --port COMx --drone-id 1 --drop-ack
```
Expected: 模拟器能看到同一 `seq`、**载荷字节完全一致**的 `MissionAssign` 约每 100 ms 重发，最多 4 次；固件 `tx_fail` 计数增加。（若重传帧字节被 ACK 覆盖而发生变化，说明 Review Focus #2 的缓冲隔离被破坏。）

- [ ] **Step 3: 重复 seq → 去重**

```bash
python tools/aircraft_sim.py --port COMx --drone-id 1 --dup
```
Expected: 固件对同一 `DroneStatus` 只打印一次业务字段，但每次重复都回 ACK。

- [ ] **Step 4: CRC 错误帧 → 重同步**

```bash
python tools/aircraft_sim.py --port COMx --drone-id 1 --crc-error
```
Expected: `crc_err` 计数增加；紧随其后的合法帧仍能正常解析。

- [ ] **Step 5: 静默 → OFFLINE/恢复**

```bash
python tools/aircraft_sim.py --port COMx --drone-id 1 --silent 5
```
Expected: 3 s 后固件打印 `link offline`；恢复发送后重新 `online`，无残留旧帧。

- [ ] **Step 6: 4 路并行**

```bash
python tools/aircraft_sim.py --ports COM7,COM8,COM9,COM10 --ids 1,2,3,4
```
Expected: 4 条链路各自独立收发，10 分钟内无串扰、无持续增长的 `crc_err/tx_fail`。

- [ ] **Step 7: 关闭测试宏并提交**

验证完成后把 `aircraft_comm_test.h` 中 `AIRCRAFT_COMM_TEST` 改为 0，重新编译确认 0 errors：
```bash
mingw32-make -j8 2>&1 | tail -5
git add application/aircraft_comm_test/aircraft_comm_test.h
git commit -m "chore(aircraft): disable temporary comm test app"
```

---

## 后续（不在本计划）

- `airport_cmd` 注册 4 条链路，替换仿真的飞机状态；
- `DroneStatus` → 充电/READY 状态；`MissionAck` → 派单确认；`MissionReport` → 架次结束与统计；
- `PushOutCmd` 与 `airport_motor_cmd` 的齿条电机推出联动；
- 需要时补 DockCommand / TimeSync / FaultEvent。
