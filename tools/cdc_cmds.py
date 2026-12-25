"""Send console commands to one CDC port, one per line with a delay, and print the replies.

usage: cdc_cmds.py PORT DELAY_S CMD [CMD ...]
"""
import sys
import time

import serial

port, delay = sys.argv[1], float(sys.argv[2])
s = serial.Serial(port, 115200, timeout=0.2)
s.dtr = True
time.sleep(0.5)
s.read(65536)
out = b""
for cmd in sys.argv[3:]:
    s.write(cmd.encode() + b"\n")
    end = time.time() + delay
    while time.time() < end:
        out += s.read(4096)
s.close()
for line in out.decode(errors="replace").splitlines():
    if "Total TPS" not in line:
        print(line)
