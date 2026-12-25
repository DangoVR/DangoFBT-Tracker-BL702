"""Ask an app console to reboot into boot2 USB IAP. usage: PORT

Sends the BOUFFALOLAB5555RESET magic (ported fork firmware) and 'b' (m0probe/rftest).
DTR stays low, so the fork's serial/console lifecycle never starts (a broken build can't crash
on it before the magic arrives).
"""
import sys
import time

import serial

s = serial.Serial()
s.port = sys.argv[1]
s.baudrate = 115200
s.timeout = 0.5
s.dtr = False
s.rts = False
s.open()
time.sleep(0.2)
try:
    s.write(b"BOUFFALOLAB5555RESET")
    time.sleep(0.3)
    s.write(b"b")
    time.sleep(0.3)
    s.close()
except Exception:  # noqa: BLE001 - device drops off the bus
    pass
