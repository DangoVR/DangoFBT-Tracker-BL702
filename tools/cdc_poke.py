"""Open a CDC port, write N bytes of 0x55 once, try to read, report each step. usage: cdc_poke.py PORT N"""
import sys
import time

import serial

port, n = sys.argv[1], int(sys.argv[2])
s = serial.Serial(port, 2000000, timeout=0.3)
print("opened; dtr", s.dtr)
time.sleep(0.2)
try:
    w = s.write(b"\x55" * n)
    s.flush()
    print("wrote", w)
except Exception as e:  # noqa: BLE001
    print("write error:", e)
try:
    print("read:", s.read(64))
except Exception as e:  # noqa: BLE001
    print("read error:", e)
s.close()
