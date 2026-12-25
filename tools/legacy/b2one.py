"""Handshake with boot2, then send JEDEC-ID commands with the given payload sizes; print each reply.

usage: b2one.py PORT SIZE [SIZE ...]
"""
import struct
import sys
import time

import serial

s = serial.Serial(sys.argv[1], 2000000, timeout=1)
time.sleep(0.1)
s.reset_input_buffer()
s.write(b"\x55" * 16)
print("handshake", s.read(2))
for n in map(int, sys.argv[2:]):
    s.timeout = 0.5
    s.write(bytes([0x36, 0]) + struct.pack("<H", n) + bytes(n))
    print(f"payload {n}: reply {s.read(8).hex()}", flush=True)
s.close()
