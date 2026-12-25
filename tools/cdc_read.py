"""Open a CDC port with DTR set, optionally send text, print what arrives. usage: cdc_read.py PORT SECONDS [SEND]"""
import sys
import time

import serial

port, secs = sys.argv[1], float(sys.argv[2])
send = sys.argv[3].encode() if len(sys.argv) > 3 else b""
s = serial.Serial(port, 115200, timeout=0.2)
s.dtr = True
if send:
    time.sleep(0.3)
    s.write(send)
end = time.time() + secs
while time.time() < end:
    data = s.read(512)
    if data:
        sys.stdout.write(data.decode(errors="replace"))
        sys.stdout.flush()
s.close()
