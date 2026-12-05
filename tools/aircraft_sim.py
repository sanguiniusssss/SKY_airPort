#!/usr/bin/env python3
"""PC drone simulator for the SKY_airPort aircraft UART protocol.

The computer acts as one or more drones, connected to the airport board with
USB-TTL adapters (115200 8N1, common ground).

Examples:
  python tools/aircraft_sim.py --self-test
  python tools/aircraft_sim.py --port COM7 --drone-id 1
  python tools/aircraft_sim.py --ports COM7,COM8,COM9,COM10 --ids 1,2,3,4
"""

import argparse
import struct
import sys
import threading
import time

SOF = 0xA5
VER = 0x01
HEADER_LEN = 7
CRC_LEN = 2
MAX_PAYLOAD = 96

MSG_ACK = 0x00
MSG_STATUS = 0x01
MSG_REPORT = 0x02
MSG_MISSION_ACK = 0x03
MSG_ASSIGN = 0x81
MSG_PUSH = 0x82

DRONE_CHARGING = 2
RESULT_DONE = 1


def crc16(data: bytes) -> int:
    """CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, xorout 0."""
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF
    return crc


def encode(msg_type: int, seq: int, payload: bytes) -> bytes:
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload too large")
    seq &= 0xFFFF
    body = bytes([VER, msg_type, seq & 0xFF, (seq >> 8) & 0xFF,
                  len(payload) & 0xFF, (len(payload) >> 8) & 0xFF]) + payload
    crc = crc16(body)
    return bytes([SOF]) + body + bytes([crc & 0xFF, (crc >> 8) & 0xFF])


class Parser:
    """Byte-stream parser with the same resync rules as the firmware."""

    def __init__(self):
        self.buf = bytearray()

    def feed(self, data: bytes):
        self.buf += data
        frames = []
        while True:
            b = self.buf
            if not b:
                break
            if b[0] != SOF:
                del b[0]
                continue
            if len(b) < HEADER_LEN:
                break
            if b[1] != VER:
                del b[0]
                continue
            plen = b[5] | (b[6] << 8)
            if plen > MAX_PAYLOAD:
                del b[0]
                continue
            need = HEADER_LEN + plen + CRC_LEN
            if len(b) < need:
                break
            crc_rx = b[need - 2] | (b[need - 1] << 8)
            if crc16(bytes(b[1:HEADER_LEN + plen])) != crc_rx:
                del b[0]
                continue
            msg_type = b[2]
            seq = b[3] | (b[4] << 8)
            payload = bytes(b[HEADER_LEN:HEADER_LEN + plen])
            frames.append((msg_type, seq, payload))
            del b[:need]
        return frames


def decode_first(frame: bytes):
    frames = Parser().feed(frame)
    return frames[0] if frames else None


def mission_ack_payload(drone_id: int, mission_id: int, accepted: int = 1, reason: int = 0) -> bytes:
    return struct.pack("<BHBB", drone_id, mission_id & 0xFFFF, accepted, reason)


class DroneSim(threading.Thread):
    def __init__(self, serial_mod, port, drone_id, args, stop_event, report_event):
        super().__init__(daemon=True)
        self.ser = serial_mod.Serial(port, 115200, timeout=0.05)
        self.port = port
        self.drone_id = drone_id
        self.args = args
        self.stop = stop_event
        self.report_event = report_event
        self.parser = Parser()
        self.seq = 0
        self.last_mission = 0
        self.report_seq = 0
        self.report_mission = 0
        self.pending_report = False
        self.report_next = 0.0
        self.pending_mission_ack = None
        self.mack_next = 0.0
        self.silent_until = time.monotonic() + max(0.0, args.silent)

    def next_seq(self):
        self.seq = (self.seq + 1) & 0xFFFF
        return self.seq

    def silent(self):
        return time.monotonic() < self.silent_until

    def write(self, frame: bytes):
        try:
            self.ser.write(frame)
        except Exception as exc:  # serial unplugged
            print(f"[drone {self.drone_id}] serial write failed: {exc}")
            self.stop.set()

    def send_ack(self, acked_type, acked_seq, result=0, reason=0):
        if self.args.drop_ack or self.silent():
            return
        payload = struct.pack("<BHBB", acked_type, acked_seq & 0xFFFF, result, reason)
        self.write(encode(MSG_ACK, acked_seq, payload))

    def send_status(self):
        seq = self.next_seq()
        payload = struct.pack("<BBBHH", self.drone_id, DRONE_CHARGING,
                              max(0, min(100, self.args.battery)), 12000, self.last_mission)
        frame = encode(MSG_STATUS, seq, payload)
        if self.args.crc_error:
            bad = bytearray(frame)
            bad[-1] ^= 0xFF
            self.write(bytes(bad))
        self.write(frame)
        if self.args.dup:
            self.write(frame)  # same seq: airport must ACK but deliver once

    def start_report(self):
        self.report_seq = self.next_seq()
        self.report_mission = (self.report_mission + 1) & 0xFFFF or 1
        self.pending_report = True
        self.report_next = 0.0

    def send_report(self):
        payload = struct.pack("<BHBBBB", self.drone_id, self.report_mission,
                              RESULT_DONE, 1, 0, max(0, min(100, self.args.battery)))
        self.write(encode(MSG_REPORT, self.report_seq, payload))
        self.report_next = time.monotonic() + 0.2

    def queue_mission_ack(self, mission_id):
        self.pending_mission_ack = (self.next_seq(), mission_id)
        self.mack_next = 0.0

    def send_mission_ack(self):
        seq, mission_id = self.pending_mission_ack
        accepted = 0 if self.args.reject else 1
        reason = 2 if self.args.reject else 0  # 2 = LOW_BATTERY (test-only reject path)
        payload = mission_ack_payload(self.drone_id, mission_id, accepted, reason)
        self.write(encode(MSG_MISSION_ACK, seq, payload))
        self.mack_next = time.monotonic() + 0.2

    def handle(self, msg_type, seq, payload):
        if msg_type == MSG_ASSIGN and len(payload) == 6:
            mission, drone, tpos, tpart, hits = struct.unpack("<HBBBB", payload)
            self.last_mission = mission
            pos = {0: "R", 1: "B"}.get(tpos, tpos)
            part = {0: "top", 1: "middle", 2: "bottom"}.get(tpart, tpart)
            print(f"[drone {self.drone_id}] MissionAssign mission={mission} drone={drone} "
                  f"target={pos} part={part} hits={hits}")
            self.send_ack(msg_type, seq)
            self.queue_mission_ack(mission)
        elif msg_type == MSG_PUSH and len(payload) == 3:
            mission, push = struct.unpack("<HB", payload)
            print(f"[drone {self.drone_id}] PushOutCmd mission={mission} push={push}")
            self.send_ack(msg_type, seq)
        elif msg_type == MSG_ACK and len(payload) == 5:
            acked_type, acked_seq, result, reason = struct.unpack("<BHBB", payload)
            print(f"[drone {self.drone_id}] ACK acked_type=0x{acked_type:02X} "
                  f"seq={acked_seq} result={result} reason={reason}")
            if self.pending_report and acked_type == MSG_REPORT and acked_seq == self.report_seq:
                self.pending_report = False
                print(f"[drone {self.drone_id}] MissionReport ACKed (result={result} reason={reason})")
            if (self.pending_mission_ack is not None
                    and acked_type == MSG_MISSION_ACK
                    and acked_seq == self.pending_mission_ack[0]):
                mission = self.pending_mission_ack[1]
                self.pending_mission_ack = None
                print(f"[drone {self.drone_id}] MissionAck ACKed mission={mission}")
        else:
            print(f"[drone {self.drone_id}] unknown type=0x{msg_type:02X} len={len(payload)}")
            self.send_ack(msg_type, seq, result=1, reason=4)

    def run(self):
        last_status = time.monotonic() - 1.0
        print(f"[drone {self.drone_id}] {self.port} open, state=CHARGING")
        try:
            while not self.stop.is_set():
                data = self.ser.read(128)
                if data:
                    for msg_type, seq, payload in self.parser.feed(data):
                        self.handle(msg_type, seq, payload)

                now = time.monotonic()
                if self.report_event.is_set():
                    self.report_event.clear()
                    self.start_report()

                if not self.silent():
                    if now - last_status >= 1.0:
                        last_status = now
                        self.send_status()
                    if self.pending_report and now >= self.report_next:
                        self.send_report()
                    if self.pending_mission_ack is not None and now >= self.mack_next:
                        self.send_mission_ack()

                time.sleep(0.005)
        finally:
            self.ser.close()


def self_test() -> int:
    ma = bytes.fromhex("A5 01 81 01 00 06 00 34 12 01 01 01 02 E2 02")
    ds = bytes.fromhex("A5 01 01 01 00 07 00 01 02 5A E0 2E 00 00 68 7E")
    failures = 0

    def check(name, cond):
        nonlocal failures
        print(("CHECK OK   " if cond else "CHECK FAIL ") + name)
        if not cond:
            failures += 1

    check("encode MissionAssign", encode(MSG_ASSIGN, 1, bytes.fromhex("34 12 01 01 01 02")) == ma)
    check("encode DroneStatus", encode(MSG_STATUS, 1, bytes.fromhex("01 02 5A E0 2E 00 00")) == ds)

    frame = decode_first(ma)
    check("decode MissionAssign", frame is not None and frame[0] == MSG_ASSIGN and frame[1] == 1
          and frame[2] == bytes.fromhex("34 12 01 01 01 02"))

    both = Parser()
    frames = both.feed(ma + ds)
    check("two frames in one chunk", len(frames) == 2)

    bad = bytearray(ma)
    bad[-1] ^= 0xFF
    check("bad CRC rejected", decode_first(bytes(bad)) is None)

    resync = Parser()
    frames = resync.feed(bytes([0x00, 0x11, 0xA5, 0x00]) + ma)
    check("resync after junk", len(frames) == 1 and frames[0][0] == MSG_ASSIGN)
    check("mission_ack payload", mission_ack_payload(1, 0x1234, 1, 0) == bytes.fromhex("01 34 12 01 00"))

    print("self-test PASSED" if failures == 0 else f"self-test FAILED ({failures})")
    return 0 if failures == 0 else 1


def main() -> int:
    ap = argparse.ArgumentParser(description="SKY_airPort drone simulator")
    ap.add_argument("--self-test", action="store_true")
    ap.add_argument("--port", help="single serial port, e.g. COM7")
    ap.add_argument("--drone-id", type=int, default=1)
    ap.add_argument("--ports", help="comma list, e.g. COM7,COM8,COM9,COM10")
    ap.add_argument("--ids", help="comma list matching --ports, e.g. 1,2,3,4")
    ap.add_argument("--battery", type=int, default=90)
    ap.add_argument("--drop-ack", action="store_true")
    ap.add_argument("--dup", action="store_true")
    ap.add_argument("--crc-error", action="store_true")
    ap.add_argument("--silent", type=float, default=0.0, help="stay silent for N seconds at start")
    ap.add_argument("--reject", action="store_true", help="reply MissionAck accepted=0 (LOW_BATTERY)")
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
    finally:
        stop.set()
        for sim in sims:
            sim.join(timeout=1.0)
    print("bye")
    return 0


if __name__ == "__main__":
    sys.exit(main())
