#!/usr/bin/env python3
"""
bt_serial_test_client.py - Laptop-side stand-in for Unity on the Pi <-> Unity Bluetooth link.

Opens the Pi's Bluetooth serial port (Windows: the paired Pi's *Outgoing* COM port; Linux: an
rfcomm device or a socat pty) and speaks the text protocol from base/include/unity_link.h:
    Pi -> laptop:  IMU <handle> <seq> <roll> <pitch> <yaw> <w> <x> <y> <z>
                   POS <x> <y> <z>
                   ERR <message>
    laptop -> Pi:  CMD <id>
Prints each handle's latest orientation, its rate in Hz and any sequence gaps, so the Pi side
can be checked without Unity.

Usage:
    python tools/bt_serial_test_client.py --port COM5
    python tools/bt_serial_test_client.py --port COM5 --cmd 1        # also send "CMD 1" on connect
    python3 tools/bt_serial_test_client.py --port /tmp/laptop --raw  # print every line as received
    python3 tools/bt_serial_test_client.py --port /tmp/laptop --duration 5   # exit after 5 s

Requires: pyserial  (pip install pyserial)
"""
import argparse
import sys
import time

try:
    import serial  # pyserial
except ImportError:
    sys.exit("pyserial is not installed: pip install pyserial")


def parse_args():
    p = argparse.ArgumentParser(description="SynDex Bluetooth serial test client (Unity stand-in)")
    p.add_argument("--port", required=True,
                   help="serial port: Windows Outgoing COM port of the paired Pi (e.g. COM5), "
                        "or a Linux tty/pty path")
    p.add_argument("--baud", type=int, default=115200, help="baud (ignored by Bluetooth SPP)")
    p.add_argument("--cmd", type=int, action="append", default=[],
                   help="send 'CMD <id>' after connecting (repeatable)")
    p.add_argument("--raw", action="store_true", help="print every received line")
    p.add_argument("--interval", type=float, default=1.0, help="summary print interval (s)")
    p.add_argument("--duration", type=float, default=0.0, help="exit after N seconds (0 = forever)")
    return p.parse_args()


class HandleStats:
    def __init__(self):
        self.last = None          # (seq, roll, pitch, yaw, w, x, y, z)
        self.last_seq = None
        self.count = 0            # samples since last summary
        self.total = 0
        self.gaps = 0             # missing sequence numbers (total)

    def add(self, seq, values):
        if self.last_seq is not None:
            step = (seq - self.last_seq) & 0xFFFF
            if 1 < step < 0x8000:
                self.gaps += step - 1
        self.last_seq = seq
        self.last = (seq, *values)
        self.count += 1
        self.total += 1


def main():
    args = parse_args()
    try:
        port = serial.Serial(args.port, args.baud, timeout=0.2)
    except serial.SerialException as e:
        sys.exit(f"could not open {args.port}: {e}\n"
                 "Windows: use the paired Pi's *Outgoing* COM port and make sure Unity or another "
                 "program does not hold it. Pi: `sudo rfcomm watch hci0 1` must be running.")
    print(f"connected to {args.port}")
    for cmd in args.cmd:
        port.write(f"CMD {cmd}\n".encode("ascii"))
        print(f"sent CMD {cmd}")

    stats = {}
    buf = b""
    start = last_summary = time.monotonic()
    bad_lines = 0
    try:
        while args.duration <= 0 or time.monotonic() - start < args.duration:
            chunk = port.read(port.in_waiting or 1)
            if chunk:
                buf += chunk
                while b"\n" in buf:
                    raw, buf = buf.split(b"\n", 1)
                    line = raw.decode("ascii", errors="replace").strip()
                    if not line:
                        continue
                    if args.raw:
                        print(line)
                    parts = line.split()
                    try:
                        if parts[0] == "IMU" and len(parts) == 10:
                            handle, seq = int(parts[1]), int(parts[2])
                            stats.setdefault(handle, HandleStats()).add(seq, [float(v) for v in parts[3:]])
                        elif parts[0] == "POS" and len(parts) == 4:
                            if not args.raw:
                                print(f"POS {parts[1]} {parts[2]} {parts[3]}")
                        elif parts[0] == "ERR":
                            print(f"[Pi] {line}")
                        else:
                            bad_lines += 1
                            print(f"unrecognised line: {line!r}")
                    except ValueError:
                        bad_lines += 1
                        print(f"malformed line: {line!r}")

            now = time.monotonic()
            if now - last_summary >= args.interval:
                dt = now - last_summary
                last_summary = now
                if not stats:
                    print("waiting for IMU lines ...")
                for h in sorted(stats):
                    s = stats[h]
                    if s.last is None:
                        continue
                    seq, roll, pitch, yaw, w, x, y, z = s.last
                    print(f"handle {h}: {s.count / dt:6.1f} Hz  seq {int(seq):5d}  "
                          f"rpy=({roll:7.1f},{pitch:6.1f},{yaw:7.1f})  "
                          f"q=({w:+.3f},{x:+.3f},{y:+.3f},{z:+.3f})  gaps={s.gaps}")
                    s.count = 0
    except KeyboardInterrupt:
        pass
    except serial.SerialException as e:
        print(f"serial error (link dropped?): {e}")
    finally:
        port.close()
    totals = ", ".join(f"handle {h}: {s.total} samples, {s.gaps} missing" for h, s in sorted(stats.items()))
    print(f"done. {totals or 'no IMU samples'}; bad lines: {bad_lines}")


if __name__ == "__main__":
    main()
