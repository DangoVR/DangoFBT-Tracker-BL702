"""Count lost replies from boot2's USB IAP per command shape.

usage: b2stress.py PORT [N]
Sends JEDEC-ID (0x36, ignores payload) with payloads of various sizes, and single-packet
4 KiB erases at 0x60000 (inside the app partition), and reports how many replies never arrive.
"""
import struct
import sys
import time

import serial

port = sys.argv[1]
N = int(sys.argv[2]) if len(sys.argv) > 2 else 200
s = serial.Serial(port, 2000000, timeout=1)
time.sleep(0.1)
s.reset_input_buffer()
s.write(b"\x55" * 16)
if s.read(2) != b"OK":
    raise SystemExit("handshake failed")


def trial(cid, payload, want, timeout):
    s.timeout = timeout
    s.write(bytes([cid, 0]) + struct.pack("<H", len(payload)) + payload)
    r = s.read(want)
    return r[:2] == b"OK"


for name, cid, plen, want, tmo, n in [
    ("jedec  0B (1 pkt)", 0x36, 0, 8, 0.3, N),
    ("jedec 56B (1 pkt)", 0x36, 56, 8, 0.3, N),
    ("jedec 60B (1 full pkt + 0)", 0x36, 60, 8, 0.3, N),
    ("jedec 124B (2 pkts)", 0x36, 124, 8, 0.3, N),
    ("jedec 260B (5 pkts)", 0x36, 260, 8, 0.3, N),
    ("jedec 1020B (16 pkts)", 0x36, 1020, 8, 0.3, N),
    ("erase 4K (1 pkt, slow)", 0x30, None, 2, 1.0, max(N // 5, 20)),
]:
    lost = 0
    t0 = time.time()
    for i in range(n):
        if cid == 0x30:
            payload = struct.pack("<II", 0x60000, 0x60FFF)
        else:
            payload = bytes(plen)
        if not trial(cid, payload, want, tmo):
            lost += 1
        s.reset_input_buffer()
    print(f"{name:28s} lost {lost}/{n} ({(time.time() - t0):.1f}s)", flush=True)
s.close()
