#!/usr/bin/env python3
"""Bus master / monitor for the sensor node (SocketCAN via python-can).

* sends the 0x200 heartbeat every 100 ms (counter + CRC, see node_messages.h)
* checks every 0x100 / 0x101 frame from the node: length, CRC, counter
* reports the node's data as STALE when no valid frame arrived for 500 ms
* decodes the status frame (validity bits, SAFE flag, fault mask)

Fault injection from the bus side:
  --corrupt-heartbeat  flip a bit in every heartbeat -> node must go SAFE
  --no-heartbeat       stop sending (node goes SAFE if APP_HEARTBEAT_REQUIRED=1)

  pip install python-can
  sudo ip link set can0 up type can bitrate <rate matching the MCP2515 setup>
  tools/can_master.py --channel can0
  tools/can_master.py --selftest      # no hardware needed, used in CI

Same algorithm as Core/Src/can_protocol.c; --selftest checks reference
frames produced by the C implementation.
"""
import argparse
import sys
import time

ID_IMU, ID_STATUS, ID_HEARTBEAT = 0x100, 0x101, 0x200
STALE_MS = 500
MAX_COUNTER_DELTA = 2
FAULT_NAMES = ["IMU", "DIST", "ADC", "STALE_DATA", "CAN_RX", "HB_TIMEOUT"]


def crc8_j1850(data):
    crc = 0xFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1D) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc ^ 0xFF


def frame_crc(can_id, data):
    can_id &= 0x7FF
    return crc8_j1850(bytes([can_id >> 8, can_id & 0xFF]) + bytes(data))


def pack(can_id, payload, counter):
    body = bytes(payload) + bytes([counter & 0xFF])
    return body + bytes([frame_crc(can_id, body)])


class RxChecker:
    def __init__(self, can_id, dlc, now_ms):
        self.can_id, self.dlc = can_id, dlc
        self.synced, self.last_counter, self.last_ok_ms = False, 0, now_ms

    def check(self, data, now_ms):
        if len(data) != self.dlc:
            return "LENGTH"
        if frame_crc(self.can_id, data[:-1]) != data[-1]:
            return "CRC"
        counter = data[-2]
        if self.synced:
            delta = (counter - self.last_counter) & 0xFF
            if delta == 0:
                return "REPEAT"
            self.last_counter = counter
            if delta > MAX_COUNTER_DELTA:
                return "JUMP"
        self.synced, self.last_counter, self.last_ok_ms = True, counter, now_ms
        return "OK"

    def stale(self, now_ms):
        return (now_ms - self.last_ok_ms) > STALE_MS


def decode_status(d):
    status, faults = d[4], d[5]
    valid = [n for bit, n in enumerate(["IMU", "DIST", "ADC"]) if status & (1 << bit)]
    active = [n for bit, n in enumerate(FAULT_NAMES) if faults & (1 << bit)]
    mode = "SAFE" if status & 0x80 else "NORMAL"
    return (f"{mode} dist={int.from_bytes(d[0:2], 'big')} pot={int.from_bytes(d[2:4], 'big')} "
            f"valid={','.join(valid) or '-'} faults={','.join(active) or '-'}")


def selftest():
    assert crc8_j1850(b"123456789") == 0x4B
    # Reference frames printed by the C implementation (can_protocol.c).
    assert pack(ID_HEARTBEAT, [0x00], 0x2A) == bytes([0x00, 0x2A, 0x2B])
    assert pack(ID_STATUS, [0x04, 0x56, 0x0F, 0xFF, 0x07, 0x00], 0x05) == \
        bytes([0x04, 0x56, 0x0F, 0xFF, 0x07, 0x00, 0x05, 0xDB])
    rx = RxChecker(ID_HEARTBEAT, 3, 0)
    assert rx.check(pack(ID_HEARTBEAT, [0], 1), 10) == "OK"
    assert rx.check(pack(ID_HEARTBEAT, [0], 1), 20) == "REPEAT"
    bad = bytearray(pack(ID_HEARTBEAT, [0], 2))
    bad[0] ^= 1
    assert rx.check(bytes(bad), 30) == "CRC"
    assert rx.stale(600) and not rx.stale(500)
    print("can_master selftest OK")
    return 0


def run(args):
    import can  # python-can, only needed with hardware

    bus = can.Bus(interface=args.interface, channel=args.channel)
    now = lambda: int(time.monotonic() * 1000)
    checkers = {ID_IMU: RxChecker(ID_IMU, 8, now()), ID_STATUS: RxChecker(ID_STATUS, 8, now())}
    stale_reported = {k: False for k in checkers}
    hb_counter, next_hb = 0, now()

    while True:
        t = now()
        if not args.no_heartbeat and t >= next_hb:
            data = bytearray(pack(ID_HEARTBEAT, [0x00], hb_counter))
            if args.corrupt_heartbeat:
                data[0] ^= 0x01
            bus.send(can.Message(arbitration_id=ID_HEARTBEAT, data=data, is_extended_id=False))
            hb_counter = (hb_counter + 1) & 0xFF
            next_hb = t + 100

        msg = bus.recv(timeout=0.01)
        t = now()
        if msg is not None and msg.arbitration_id in checkers:
            result = checkers[msg.arbitration_id].check(bytes(msg.data), t)
            if result != "OK":
                print(f"{t:>10} 0x{msg.arbitration_id:03X} REJECTED: {result}")
            elif msg.arbitration_id == ID_STATUS:
                stale_reported[ID_STATUS] = False
                print(f"{t:>10} 0x101 {decode_status(msg.data)}")
            else:
                stale_reported[ID_IMU] = False
                x, y, z = (int.from_bytes(msg.data[i:i + 2], "big", signed=True) for i in (0, 2, 4))
                if args.verbose:
                    print(f"{t:>10} 0x100 imu x={x} y={y} z={z}")

        for can_id, checker in checkers.items():
            if checker.stale(t) and not stale_reported[can_id]:
                print(f"{t:>10} 0x{can_id:03X} STALE: no valid frame for {STALE_MS} ms")
                stale_reported[can_id] = True


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--interface", default="socketcan")
    p.add_argument("--channel", default="can0")
    p.add_argument("--corrupt-heartbeat", action="store_true")
    p.add_argument("--no-heartbeat", action="store_true")
    p.add_argument("--verbose", action="store_true", help="print every IMU frame")
    p.add_argument("--selftest", action="store_true")
    args = p.parse_args()
    return selftest() if args.selftest else run(args)


if __name__ == "__main__":
    sys.exit(main())
