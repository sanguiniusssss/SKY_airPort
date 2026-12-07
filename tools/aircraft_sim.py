#!/usr/bin/env python3
"""PC drone simulator for the SKY_airPort aircraft link.

Uses the framework's vision / upper-computer protocol (seasky_protocol):
  A5 | data_length(u16 LE) | CRC8 | cmd_id(u16 LE) | flags(u16 LE) | float... | CRC16
CRC8  = SHT75 table, init 0x00, poly 0x31, covers the first 3 bytes.
CRC16 = Modbus (poly 0xA001, init 0xFFFF), covers everything except the last 2 bytes.
No seq / ACK / retry.

Message mapping:
  0x01 DroneStatus    drone->airport: flags=(state<<8)|drone_id, float[battery_pct, battery_mv, mission_id]
  0x02 MissionReport  drone->airport: flags=(result<<8)|hits_done, float[mission_id, abort_reason, battery_end_pct]
  0x03 MissionAck     drone->airport: flags=(accepted<<8)|reason, float[mission_id]
  0x81 MissionAssign  airport->drone: flags=(drone_id<<8)|(hit_count<<4)|(target_part<<1)|target_pos,
                                      float[mission_id]
  0x82 PushOutCmd     airport->drone: flags=will_push_out, float[mission_id]

Examples:
  python tools/aircraft_sim.py --self-test
  python tools/aircraft_sim.py --port COM3 --drone-id 1
  python tools/aircraft_sim.py --ports COM3,COM4,COM5,COM6 --ids 1,2,3,4
"""

import argparse
import struct
import sys
import threading
import time

SOF = 0xA5
OFFSET = 8          # A5 | len(2) | CRC8 | cmd(2) | flags(2)
MAX_FLOATS = 3

CMD_STATUS = 0x01
CMD_REPORT = 0x02
CMD_MISSION_ACK = 0x03
CMD_ASSIGN = 0x81
CMD_PUSH = 0x82

DRONE_CHARGING = 2
RESULT_DONE = 1


def crc8(data: bytes) -> int:
    """CRC-8, poly 0x31, init 0x00, MSB-first (SHT75 table)."""
    crc = 0x00
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x31) & 0xFF if (crc & 0x80) else (crc << 1) & 0xFF
    return crc


def crc16(data: bytes) -> int:
    """CRC-16/MODBUS, poly 0xA001 (reflected), init 0xFFFF."""
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc >> 1) ^ 0xA001) & 0xFFFF if (crc & 1) else (crc >> 1) & 0xFFFF
    return crc


def encode(cmd: int, flags: int, floats) -> bytes:
    payload = struct.pack("<%df" % len(floats), *floats) if floats else b""
    data_len = len(payload) + 2
    head = bytes([SOF, data_len & 0xFF, (data_len >> 8) & 0xFF])
    body = head + bytes([crc8(head),
                         cmd & 0xFF, (cmd >> 8) & 0xFF,
                         flags & 0xFF, (flags >> 8) & 0xFF]) + payload
    c = crc16(body)
    return body + bytes([c & 0xFF, (c >> 8) & 0xFF])


def decode(frame: bytes):
    """Decode one frame (no stream resync). Returns (cmd, flags, floats) or None."""
    if len(frame) < OFFSET or frame[0] != SOF:
        return None
    if crc8(frame[:3]) != frame[3]:
        return None
    data_len = frame[1] | (frame[2] << 8)
    if data_len < 2:
        return None
    total = OFFSET + data_len
    if len(frame) < total:
        return None
    if crc16(frame[:total - 2]) != (frame[total - 2] | (frame[total - 1] << 8)):
        return None
    cmd = frame[4] | (frame[5] << 8)
    flags = frame[6] | (frame[7] << 8)
    n = (data_len - 2) // 4
    floats = list(struct.unpack("<%df" % n, frame[8:8 + 4 * n])) if n else []
    return cmd, flags, floats


class Parser:
    """Byte-stream parser with SOF resync and CRC validation."""

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data: bytes):
        self.buf += data
        frames = []
        while True:
            b = self.buf
            idx = b.find(SOF)
            if idx < 0:
                self.buf.clear()
                break
            if idx > 0:
                del b[:idx]
            if len(b) < OFFSET:
                break
            if crc8(bytes(b[:3])) != b[3]:
                del b[0]
                continue
            data_len = b[1] | (b[2] << 8)
            if data_len < 2:
                del b[0]
                continue
            total = OFFSET + data_len
            if len(b) < total:
                break
            if crc16(bytes(b[:total - 2])) != (b[total - 2] | (b[total - 1] << 8)):
                del b[0]
                continue
            cmd = b[4] | (b[5] << 8)
            flags = b[6] | (b[7] << 8)
            n = (data_len - 2) // 4
            floats = list(struct.unpack("<%df" % n, bytes(b[8:8 + 4 * n]))) if n else []
            frames.append((cmd, flags, floats))
            del b[:total]
        return frames


class DroneSim(threading.Thread):
    def __init__(self, serial_mod, port, drone_id, args, stop_event, report_event):
        super().__init__(daemon=True)
        self.ser = serial_mod.Serial(port, 115200, timeout=0.002)
        self.port = port
        self.drone_id = drone_id
        self.args = args
        self.stop = stop_event
        self.report_event = report_event
        self.parser = Parser()
        self.last_mission = 0
        self.report_mission = 0
        self.sent = 0
        self.silent_until = time.monotonic() + max(0.0, args.silent)

    def silent(self):
        return time.monotonic() < self.silent_until

    def write(self, frame: bytes):
        try:
            self.ser.write(frame)
        except Exception as exc:
            print(f"[drone {self.drone_id}] serial write failed: {exc}")
            self.stop.set()

    def send_status(self):
        flags = (DRONE_CHARGING << 8) | self.drone_id
        frame = encode(CMD_STATUS, flags,
                       [max(0, min(100, self.args.battery)), float(self.args.mv),
                        float(self.last_mission)])
        if self.args.crc_error:
            bad = bytearray(frame)
            bad[-1] ^= 0xFF
            self.write(bytes(bad))
        self.write(frame)
        self.sent += 1
        if self.args.dup:
            self.write(frame)

    def send_mission_ack(self, mission_id):
        if self.args.no_mission_ack or self.silent():
            return
        accepted = 0 if self.args.reject else 1
        reason = 2 if self.args.reject else 0  # 2 = LOW_BATTERY (test-only reject)
        flags = (accepted << 8) | reason
        self.write(encode(CMD_MISSION_ACK, flags, [float(mission_id)]))

    def send_report(self):
        self.report_mission = (self.report_mission + 1) & 0xFFFF or 1
        flags = (RESULT_DONE << 8) | 1
        self.write(encode(CMD_REPORT, flags,
                          [float(self.report_mission), 0.0, float(self.args.battery)]))

    def handle(self, cmd, flags, floats):
        if cmd == CMD_ASSIGN and floats:
            mission = int(floats[0])
            self.last_mission = mission
            target_pos = flags & 0x01
            target_part = (flags >> 1) & 0x03
            hit_count = (flags >> 4) & 0x03
            drone_id = (flags >> 8) & 0x0F
            pos = {0: "R", 1: "B"}.get(target_pos, target_pos)
            part = {0: "top", 1: "middle", 2: "bottom"}.get(target_part, target_part)
            print(f"[drone {self.drone_id}] MissionAssign mission={mission} drone={drone_id} "
                  f"target={pos} part={part} hits={hit_count}")
            self.send_mission_ack(mission)
        elif cmd == CMD_PUSH and floats:
            mission = int(floats[0])
            push = flags & 0x01
            print(f"[drone {self.drone_id}] PushOutCmd mission={mission} push={push}")
        else:
            print(f"[drone {self.drone_id}] unknown cmd=0x{cmd:02X} flags=0x{flags:04X} "
                  f"floats={len(floats)}")

    def run(self):
        interval = 1.0 / max(0.1, self.args.hz)
        start_time = time.monotonic()
        last_status = start_time - interval
        print(f"[drone {self.drone_id}] {self.port} open, state=CHARGING, hz={self.args.hz}")
        try:
            while not self.stop.is_set():
                data = self.ser.read(128)
                if data:
                    for cmd, flags, floats in self.parser.feed(data):
                        self.handle(cmd, flags, floats)

                now = time.monotonic()
                if self.args.duration > 0 and now - start_time >= self.args.duration:
                    self.stop.set()
                    break

                if self.report_event.is_set():
                    self.report_event.clear()
                    if not self.silent():
                        self.send_report()

                if not self.silent() and now - last_status >= interval:
                    last_status = now
                    self.send_status()

                time.sleep(0.005)
        finally:
            self.ser.close()


def self_test() -> int:
    failures = 0

    def check(name, cond):
        nonlocal failures
        print(("CHECK OK   " if cond else "CHECK FAIL ") + name)
        if not cond:
            failures += 1

    check("crc8 poly 0x31", crc8(b"\x01") == 0x31)
    check("crc16 modbus 123456789", crc16(b"123456789") == 0x4B37)

    frame = encode(CMD_ASSIGN, (1 << 8) | (2 << 4) | (1 << 1) | 1, [float(0x1234)])
    decoded = decode(frame)
    check("encode/decode roundtrip", decoded is not None and decoded[0] == CMD_ASSIGN
          and decoded[1] == ((1 << 8) | (2 << 4) | (1 << 1) | 1)
          and int(decoded[2][0]) == 0x1234)

    parser = Parser()
    frames = parser.feed(frame + frame)
    check("two frames in one chunk", len(frames) == 2)

    bad = bytearray(frame)
    bad[-1] ^= 0xFF
    check("bad CRC rejected", decode(bytes(bad)) is None)

    parser = Parser()
    frames = parser.feed(bytes([0x00, 0x11, 0xA5, 0x00]) + frame)
    check("resync after junk", len(frames) == 1 and frames[0][0] == CMD_ASSIGN)

    print("self-test PASSED" if failures == 0 else f"self-test FAILED ({failures})")
    return 0 if failures == 0 else 1


def main() -> int:
    ap = argparse.ArgumentParser(description="SKY_airPort drone simulator (vision protocol)")
    ap.add_argument("--self-test", action="store_true")
    ap.add_argument("--port", help="single serial port, e.g. COM3")
    ap.add_argument("--drone-id", type=int, default=1)
    ap.add_argument("--ports", help="comma list, e.g. COM3,COM4,COM5,COM6")
    ap.add_argument("--ids", help="comma list matching --ports, e.g. 1,2,3,4")
    ap.add_argument("--battery", type=int, default=90, help="battery percent reported in DroneStatus")
    ap.add_argument("--mv", type=int, default=12500, help="battery voltage in mV (airport uses this)")
    ap.add_argument("--hz", type=float, default=1.0, help="DroneStatus send rate in Hz")
    ap.add_argument("--duration", type=float, default=0.0, help="exit after N seconds (0 = wait for q)")
    ap.add_argument("--no-mission-ack", "--drop-ack", dest="no_mission_ack",
                    action="store_true", help="do not reply MissionAck")
    ap.add_argument("--reject", action="store_true", help="reply MissionAck accepted=0")
    ap.add_argument("--dup", action="store_true", help="send each DroneStatus twice")
    ap.add_argument("--crc-error", action="store_true", help="also send a corrupted DroneStatus")
    ap.add_argument("--silent", type=float, default=0.0, help="stay silent for N seconds at start")
    args = ap.parse_args()

    if args.self_test:
        return self_test()

    try:
        import serial  # pyserial
    except ImportError:
        print("pyserial is required: pip install pyserial", file=sys.stderr)
        return 2

    if args.ports:
        ports = [p.strip() for p in args.ports.split(",") if p.strip()]
        ids = ([int(x) for x in args.ids.split(",")] if args.ids
               else list(range(1, len(ports) + 1)))
        if len(ids) != len(ports):
            print("--ports and --ids length mismatch", file=sys.stderr)
            return 2
        specs = list(zip(ports, ids))
    elif args.port:
        specs = [(args.port, args.drone_id)]
    else:
        print("need --port or --ports (or --self-test)", file=sys.stderr)
        return 2

    stop = threading.Event()
    report = threading.Event()
    sims = []
    try:
        for port, drone_id in specs:
            sim = DroneSim(serial, port, drone_id, args, stop, report)
            sim.start()
            sims.append(sim)
    except Exception as exc:
        print(f"failed to open serial port: {exc}", file=sys.stderr)
        stop.set()
        for sim in sims:
            sim.join(timeout=0.5)
        return 2

    if args.duration > 0:
        stop.wait()
    else:
        print("输入 r + Enter 发送 MissionReport；q + Enter 退出。")
        try:
            while not stop.is_set():
                line = input().strip().lower()
                if line == "q":
                    break
                if line == "r":
                    report.set()
        except (KeyboardInterrupt, EOFError):
            pass
    stop.set()
    for sim in sims:
        sim.join(timeout=1.0)
    for sim in sims:
        print(f"[drone {sim.drone_id}] sent={sim.sent}")
    print("bye")
    return 0


if __name__ == "__main__":
    sys.exit(main())
