"""Read peripheral registers through boot2's bring-up peek command (0x51, BOOT2_REG_PEEK builds).
usage: b2peek.py PORT ADDR[:COUNT] [ADDR[:COUNT] ...]   (addresses in 0x40000000..0x4000FFFF)"""
import struct
import sys
import time

import serial

s = serial.Serial(sys.argv[1], 2000000, timeout=0.5)
s.dtr = True
time.sleep(0.1)
s.reset_input_buffer()
for attempt in range(10):
    s.write(b"\x55" * 600)
    time.sleep(0.3)
    if s.read(64):
        break
else:
    sys.exit("handshake failed")
for arg in sys.argv[2:]:
    addr, _, cnt = arg.partition(":")
    addr, cnt = int(addr, 0), int(cnt or "1", 0)
    payload = struct.pack("<II", addr, cnt)
    s.reset_input_buffer()
    s.write(bytes([0x51, 0, len(payload), 0]) + payload)
    time.sleep(0.05)
    r = s.read(4 + 4 * cnt)
    if r[:2] != b"OK":
        print(f"{addr:#010x}: reply {r.hex()}")
        continue
    for i, w in enumerate(struct.unpack(f"<{cnt}I", r[4:4 + 4 * cnt])):
        print(f"{addr + 4 * i:#010x}: {w:#010x}")
s.close()
