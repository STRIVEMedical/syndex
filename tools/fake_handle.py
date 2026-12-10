#!/usr/bin/env python3
"""
fake_handle.py - Stand-in for the ESP32 handle on the UDP link to the Pi base.

Sends TELEM_HANDLE_STATE (0x90) packets to the base exactly as the handle firmware does
(shared/messages.h: 0x7F 0xFE, type, length, 48-byte handleStatePayload, CRC-16/ARC over
type + length + payload, little-endian), with a smoothly rotating orientation. Use it to test
the Pi -> Unity path (syndex_imu_bridge) without handle hardware.

Usage:
    python3 tools/fake_handle.py --id 0                      # to the Pi on this machine
    python3 tools/fake_handle.py --id 1 --host 10.42.0.1     # to the Pi over SynDexAP
    python3 tools/fake_handle.py --id 0 --rate 100 --still   # constant orientation

No third-party packages needed.
"""
import argparse
import math
import socket
import struct
import time

SYNC = b"\x7F\xFE"
TELEM_HANDLE_STATE = 0x90
RESP_ACK = 0x82
BASE_PORT = 5005
HANDLE_PORT = 5006

# handleStatePayload (packed): linkMeta{uint8 handleId, uint16 seq}, uint8 flags,
# uint32 timestampMs, float quat[4] (w,x,y,z), float gyro[3], float accel[3]  -> 48 bytes
PAYLOAD_FMT = "<BHBI4f3f3f"
assert struct.calcsize(PAYLOAD_FMT) == 48


def crc16_arc(data: bytes) -> int:
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def build_packet(ptype: int, payload: bytes) -> bytes:
    body = bytes([ptype, len(payload)]) + payload
    return SYNC + body + struct.pack("<H", crc16_arc(body))


def euler_to_quat(roll: float, pitch: float, yaw: float):
    """ZYX Euler (rad) -> (w, x, y, z); inverse of the base's toEulerDeg."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy)


def parse_args():
    p = argparse.ArgumentParser(description="Fake SynDex handle: sends IMU state packets over UDP")
    p.add_argument("--id", type=int, default=0, help="handle ID (0 or 1)")
    p.add_argument("--host", default="127.0.0.1", help="base (Pi) IP address")
    p.add_argument("--port", type=int, default=BASE_PORT, help="base UDP port")
    p.add_argument("--rate", type=float, default=100.0, help="packets per second (real handle: 100)")
    p.add_argument("--still", action="store_true", help="send a constant orientation")
    p.add_argument("--count", type=int, default=0, help="stop after N packets (0 = run forever)")
    return p.parse_args()


def main():
    args = parse_args()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    # The base ACKs to <sender ip>:5006. Listen there if we can so ACKs can be counted (when two
    # fake handles share one machine, only the one that got port 5006 sees its ACKs).
    try:
        sock.bind(("", HANDLE_PORT if args.id == 0 else 0))
    except OSError:
        sock.bind(("", 0))
    sock.setblocking(False)

    period = 1.0 / args.rate
    start = time.monotonic()
    next_t = start
    seq = 0
    sent = acks = 0
    last_report = start
    print(f"fake handle {args.id} -> {args.host}:{args.port} at {args.rate:.0f} Hz (Ctrl+C to stop)")

    try:
        while args.count == 0 or sent < args.count:
            t = time.monotonic() - start
            if args.still:
                quat = euler_to_quat(math.radians(10), math.radians(-5), math.radians(30))
            else:
                k, ph = (1.0, 0.0) if args.id == 0 else (-0.7, 1.3)
                quat = euler_to_quat(math.radians(30) * math.sin(0.9 * t + ph),
                                     math.radians(20) * math.sin(0.6 * t + 2 * ph),
                                     k * 0.5 * t)
            payload = struct.pack(PAYLOAD_FMT, args.id, seq & 0xFFFF, 0, int(t * 1000) & 0xFFFFFFFF,
                                  *quat, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
            sock.sendto(build_packet(TELEM_HANDLE_STATE, payload), (args.host, args.port))
            seq += 1
            sent += 1

            try:  # count ACKs (best effort)
                while True:
                    data, _ = sock.recvfrom(64)
                    # ACK frame: sync, type, len, ackPayload{handleId, seq, ackedSeq}, crc
                    if len(data) >= 5 and data[:2] == SYNC and data[2] == RESP_ACK and data[4] == args.id:
                        acks += 1
            except (BlockingIOError, ConnectionResetError):
                pass

            now = time.monotonic()
            if now - last_report >= 2.0:
                last_report = now
                print(f"  sent {sent}  acks {acks}")
            next_t += period
            time.sleep(max(0.0, next_t - time.monotonic()))
    except KeyboardInterrupt:
        pass
    print(f"done: sent {sent}, acks {acks}")


if __name__ == "__main__":
    main()
