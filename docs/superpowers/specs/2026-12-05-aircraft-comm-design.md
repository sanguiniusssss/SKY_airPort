# 机场 ↔ 4 架无人机串口通信设计（v2，视觉/Seasky 帧）

- 日期：2026-12-05
- 状态：已按实现更新
- 适用工程：`SKY_airPort`（STM32F407VET6，HNU basic_framework）
- 变更：v1 的自定义帧 + ACK 方案已废弃，改为**复用框架视觉/上位机协议**（`modules/master_machine/seasky_protocol`），**不带 seq/ACK/重传**。

---

## 1. 目标与范围

机场通过 4 路 UART 与 Drone1~4 点对点通信，**只有飞机被拉回机库停靠时才通信**：

流程：飞机降落触发微动开关 → 拉回电机把飞机拉进库（飞机经过后开关立即弹开）→ **拉回到位后**机场才开始接收电压/任务结果并充电。通信/充电完成后推出，飞机经过开关会再次触发（视为推出过程而非降落），推出行程完成后停止通信并置为飞行；电机随后回 0 点，飞机起飞后开关再次弹开。上电时已在库内的飞机由周期性电压帧自动确认入库。

**双向同一种固定数据包，每次通信都带全部字段；只有电压实时变化，其余保持当前值。**

- 机→库：飞机编号、任务编号、电池电压、任务结果
- 库→机：飞机编号、任务编号、目标 R/B、上/中/下装甲板、撞击次数
- 不再有单独的“是否推出”字段：机场下发任务后直接推出，**不等飞机确认，也不处理拒绝**
- 撤销任务时下发 `mission_id = 0` 的整包

当前状态：协议 + 模块 + PC 模拟器 + `airport_cmd` 决策接入。

## 2. 物理层

| 角色 | UART | TX / RX |
|---|---|---|
| Drone1 | USART1 | PB6 / PB7 |
| Drone2 | USART2 | PA2 / PA3 |
| Drone3 | USART3 | PB10 / PB11 |
| Drone4 | USART6 | PC6 / PC7 |
| 裁判 | UART4 | PC10 / PC11 |
| 调试 | UART5 | PC12 / PD2 |

115200 8N1，无流控，3.3V TTL 全双工，共地。

## 3. 分层与文件

```
modules/aircraft_comm/aircraft_comm.h/.c   4 链路 + 消息映射 + 在线检测
modules/master_machine/seasky_protocol.*   框架视觉/上位机帧与 CRC（复用）
application/aircraft_comm_test/*           临时测试应用
tools/aircraft_sim.py                      PC 模拟器
```

模块层不直接调用 HAL；收发经 `bsp_usart`，帧编解码经 `seasky_protocol`。

## 4. 帧格式（与视觉协议完全一致）

```
A5 | data_length(u16 LE) | CRC8 | cmd_id(u16 LE) | flags(u16 LE) | float... | CRC16
```

- `data_length = 4*N + 2`（N 个 float + 2 字节 flags）；整帧 = `data_length + 8`。
- **CRC8**：SHT75 表（poly 0x31，init 0x00，MSB-first），覆盖前 3 字节（SOF + data_length），存放在第 4 字节。
- **CRC16**：Modbus（poly 0xA001，init 0xFFFF），覆盖除末尾 2 字节外的整帧。
- 多字节小端；float 为 IEEE754 小端。
- **无 seq、无 ACK、无重传**；丢包由上层/周期发送处理。

## 5. 统一数据包（cmd_id = 0x10，双向同格式）

| float 下标 | 字段 | 机→库 | 库→机 |
|---|---|---|---|
| 0 | `drone_id` 飞机编号 1~4 | ✔ | ✔ |
| 1 | `mission_id` 任务编号（0=无任务） | ✔ | ✔ |
| 2 | `battery_mv` 电池电压 mV | ✔（实时） | 0 |
| 3 | `result` 任务结果 0/1 | ✔（保持） | 0 |
| 4 | `target_pos` 目标方 0=R 1=B | 保持 | ✔ |
| 5 | `target_part` 撞击部位 0=上 1=中 2=下 | 保持 | ✔ |
| 6 | `hit_count` 要求命中数 0~3 | 保持 | ✔ |

`flags` 保留为 0。接收端校验 float 数量为 7、各字段范围合法（NaN/越界丢弃）。

## 6. 链路行为

- 接收：`bsp_usart` 的 DMA+IDLE 回调里循环解析（一次回调可含多帧，SOF 重同步）；长度校验（`data_length` ≤ 2+4×7、`last_recv_len` 足够）后整包存入链路缓存并置 new 标志。
- 发送：`get_protocol_send_data()` 组帧到每链路静态 `tx_buf`，`USARTSend(..., DMA)`；发前检查 `huart->gState == READY`，忙则返回 1。
- 取数据：任务里轮询 `AircraftCommGetMessage()`（返回是否有新数据；拷包时短暂关中断，避免撕裂）。
- 统计：链路实例内的 `rx_ok_cnt / parse_fail_cnt`（丢包测试通过 GDB 读取）。

## 7. 对外 API

```c
AircraftLinkInstance *AircraftCommRegister(UART_HandleTypeDef *usart_handle, uint8_t drone_id);
uint8_t AircraftCommSend(AircraftLinkInstance *, const AircraftMessage_s *);    /* 统一下行包 */
uint8_t AircraftCommGetMessage(AircraftLinkInstance *, AircraftMessage_s *);    /* 1=有新数据 */
```

`AircraftMessage_s` 就对应上面 7 个字段。无回调、无注册配置结构：解析结果缓存在链路内，任务里轮询取用；避免业务代码在 UART 中断里执行。

## 8. 回环验证

- 串口：Drone1=USART1（PB6/PB7），可用 DAPLink 虚拟串口（COM3）或独立 USB-TTL；115200 8N1、共地、TX/RX 交叉。
- 模拟器：
  ```bash
  py -3 tools/aircraft_sim.py --self-test
  py -3 tools/aircraft_sim.py --port COM3 --drone-id 1
  ```
- 期望：模拟器周期性发送整包（电压实时）；机场下发任务后模拟器打印 MissionAssign，按 `r` 把 `result` 置 1，后续整包携带该结果直到新任务。
- 机场端用 `mission_id` 配对结果：只有 `mission_id` 等于本次任务且 `result=1` 才认为完成。
- 飞机收到新任务后必须先把 `result` 清 0；机场在同一 `mission_id` 下先看到 0、再看到 1，才判定完成（防止旧结果误触发）。
- 异常注入：`--dup`、`--crc-error`、`--silent N`。

## 9. 非目标 / 风险

- 无 ACK/重传：机场在推出期间每 200ms 重发整包任务，不等待飞机确认，也不处理拒绝。
- 半帧/粘帧：`link_rx` 做 SOF 重同步与多帧循环；剩余不足一帧时等待下一次回调。
- 机→库只处理停靠时的整包；飞行中不通信。
- 撤销任务用 `mission_id=0` 的空整包表达。
- 裁判协议（`crc_ref.c`）与视觉协议（`crc8.c/crc16.c`）是两套 CRC，互不混用。
