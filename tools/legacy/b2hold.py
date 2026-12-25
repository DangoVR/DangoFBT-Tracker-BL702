"""Hold a boot2 USB IAP host session open (handshake, then GET_BOOTINFO every second).
usage: b2hold.py PORT SECONDS"""
import sys
import time

import serial

port, secs = sys.argv[1], float(sys.argv[2])
s = serial.Serial(port, 2000000, timeout=0.2)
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
print("session open", flush=True)
t_end = time.time() + secs
ok = 0
while time.time() < t_end:
    s.reset_input_buffer()
    s.write(bytes([0x10, 0x00, 0x00, 0x00]))
    time.sleep(0.2)
    if s.read(64)[:2] == b"OK":
        ok += 1
    time.sleep(0.8)
print(f"session closed, {ok} replies", flush=True)
s.close()
