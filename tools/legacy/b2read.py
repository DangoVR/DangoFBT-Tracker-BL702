"""Read flash through boot2's USB IAP (cmd 0x32) into a file.

usage: b2read.py PORT ADDR LEN OUTFILE
"""
import struct
import sys
import time

import serial

port, addr, length, out = sys.argv[1], int(sys.argv[2], 0), int(sys.argv[3], 0), sys.argv[4]
s = serial.Serial(port, 2000000, timeout=1)
time.sleep(0.1)
s.reset_input_buffer()
s.write(b"\x55" * 16)
if s.read(2) != b"OK":
    raise SystemExit("handshake failed")
data = bytearray()
step = 512
while len(data) < length:
    n = min(step, length - len(data))
    s.write(bytes([0x32, 0]) + struct.pack("<H", 8) + struct.pack("<II", addr + len(data), n))
    head = s.read(4)
    if head[:2] != b"OK":
        raise SystemExit(f"read failed at 0x{addr + len(data):x}: {head!r}")
    rl = struct.unpack("<H", head[2:4])[0]
    chunk = s.read(rl)
    if len(chunk) != rl:
        raise SystemExit("short read")
    data += chunk
open(out, "wb").write(data)
print(f"read {len(data)} bytes from 0x{addr:x}")
