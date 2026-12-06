# 机场 ↔ 4 架无人机串口通信设计（v2，视觉/Seasky 帧）

- 日期：2026-12-05
- 状态：已按实现更新
- 适用工程：`SKY_airPort`（STM32F407VET6，HNU basic_framework）
- 变更：v1 的自定义帧 + ACK 方案已废弃，改为**复用框架视觉/上位机协议**（`modules/master_machine/seasky_protocol`），**不带 seq/ACK/重传**。

---

## 1. 目标与范围

机场通过 4 路 UART 与 Drone1~4 点对点通信，只在停靠/充电/推出前交换信息：

- 当前电量（机→库）
- 上一个任务是否完成（机→库）
- 是否成功接收下一个任务（机→库）
- 下一个任务：目标 R/B、上/中/下装甲板、撞击次数（库→机）
- 是否将被推出机库（库→机）

v1 交付：协议 + 机场端模块 + PC 模拟器回环；不接入 `airport_cmd` 决策。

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

## 5. 消息映射（cmd_id + flags + float[]）

| cmd_id | 名称 | 方向 | flags | floats |
|---:|---|---|---|---|
| 0x01 | DroneStatus | 机→库 | `(state<<8) \| drone_id` | `[battery_pct, battery_mv, mission_id]` |
| 0x02 | MissionReport | 机→库 | `(result<<8) \| hits_done` | `[mission_id, abort_reason, battery_end_pct]` |
| 0x03 | MissionAck | 机→库 | `(accepted<<8) \| reason` | `[mission_id]` |
| 0x81 | MissionAssign | 库→机 | `(drone_id<<8) \| (hit_count<<4) \| (target_part<<1) \| target_pos` | `[mission_id]` |
| 0x82 | PushOutCmd | 库→机 | `will_push_out` | `[mission_id]` |

枚举/取值同 `aircraft_comm.h`：DroneState、MissionResult、TargetPos、TargetPart、AbortReason。
规则上空中撞击只对中部装甲计分；上/下仅作为字段保留。

## 6. 链路行为

- 接收：`bsp_usart` 的 DMA+IDLE 回调里调用 `get_protocol_info()`；长度校验（`data_length` ≤ 2+4×3、`last_recv_len` 足够）后按 cmd 存入对应结构体并置 new 标志。
- 发送：`get_protocol_send_data()` 组帧到每链路静态 `tx_buf`，`USARTSend(..., DMA)`；发前检查 `huart->gState == READY`，忙则返回 1。
- 取数据：任务里轮询 `AircraftCommGetStatus/Report/Ack()`（返回是否有新数据）。
- 在线：`AircraftCommIsOnline()` 现算（3s 内有合法帧）。
- 统计：`rx_ok_cnt / parse_fail_cnt`。

## 7. 对外 API

```c
AircraftLinkInstance *AircraftCommRegister(UART_HandleTypeDef *usart_handle, uint8_t drone_id);
uint8_t AircraftCommSend(AircraftLinkInstance *, const AircraftMessage_s *);        /* 0x81 / 0x82 */
uint8_t AircraftCommGetStatus(AircraftLinkInstance *, AircraftMessage_s *);         /* 1=有新数据 */
uint8_t AircraftCommGetReport(AircraftLinkInstance *, AircraftMessage_s *);
uint8_t AircraftCommGetMissionAck(AircraftLinkInstance *, AircraftMessage_s *);
uint8_t AircraftCommIsOnline(const AircraftLinkInstance *);
void AircraftCommGetStats(const AircraftLinkInstance *, AircraftLinkStats_s *);
```

**统一消息视图 `AircraftMessage_s`**：一个结构体包含 `cmd_id / drone_id / mission_id` 及各类消息用到的字段；
发送/接收时只填该类型用到的字段，其余为 0，用 `cmd_id` 区分。5 个专用结构体已合并，减少重复字段。

无回调、无注册配置结构：解析结果缓存在链路内，任务里轮询取用；避免业务代码在 UART 中断里执行。

## 8. 回环验证

- 串口：Drone1=USART1（PB6/PB7），可用 DAPLink 虚拟串口（COM3）或独立 USB-TTL；115200 8N1、共地、TX/RX 交叉。
- 模拟器：
  ```bash
  py -3 tools/aircraft_sim.py --self-test
  py -3 tools/aircraft_sim.py --port COM3 --drone-id 1
  ```
- 期望：机场每 2s 下发 `MissionAssign`（模拟器打印）；模拟器每秒发 `DroneStatus`、收到任务后发 `MissionAck`。
- **无 ACK 的代价**：机→库方向没有链路层确认。机场是否收到，用 `AircraftCommGetStats` 的 `rx_ok` 观察（VOFA/GDB），或由上层业务（例如任务状态变化）间接确认。
- 异常注入：`--no-mission-ack`（不回 MissionAck，旧名 `--drop-ack` 仍可用）、`--reject`（MissionAck accepted=0）、`--dup`、`--crc-error`、`--silent N`。

## 9. 非目标 / 风险

- 不接入 `airport_cmd` 决策（下一步）。
- 无 ACK/重传：关键任务需要应用层周期重发或状态确认。
- `get_protocol_info` 假设一次回调一帧；半帧/粘帧在视觉协议里不处理（本模块做了长度上限保护）。
- 裁判协议（`crc_ref.c`）与视觉协议（`crc8.c/crc16.c`）是两套 CRC，互不混用。
