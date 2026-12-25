"""Probe boot2's USB IAP handshake. usage: boot2_handshake.py PORT [--magic]"""
import sys
import time

import serial

port = sys.argv[1]
s = serial.Serial(port, 2000000, timeout=0.2)
s.dtr = True
time.sleep(0.1)
s.reset_input_buffer()
if "--magic" in sys.argv:
    s.write(b"BOUFFALOLAB5555RESET\x00\x00")
    time.sleep(0.05)
for attempt in range(5):
    s.write(b"\x55" * 600)
    t0 = time.time()
    data = b""
    while time.time() - t0 < 0.5:
        data += s.read(64)
        if data:
            break
    print(f"attempt {attempt}: {data!r} after {time.time() - t0:.3f}s")
    if data:
        break
s.close()
