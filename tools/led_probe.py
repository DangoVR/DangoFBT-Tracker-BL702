"""Drive the BL702S LED pins through the flasher app (cmd 0x53) in a repeating sequence.
usage: led_probe.py PORT SECONDS"""
import struct
import sys
import time

import serial

Z, L, H = 0, 1, 2
PINS = (0, 1, 14)
STATES = [  # (GPIO0, GPIO1, GPIO14)
    ("1", (L, H, H)),
    ("2", (L, Z, H)),
    ("3", (H, L, H)),
    ("4", (L, L, H)),
    ("5", (H, H, L)),
]
GAP = (H, H, H)

s = serial.Serial(sys.argv[1], 2000000, timeout=0.3)
s.dtr = True
time.sleep(0.1)
s.reset_input_buffer()
for _ in range(10):
    s.write(b"\x55" * 600)
    time.sleep(0.3)
    if s.read(64):
        break
else:
    sys.exit("handshake failed")


def pin(p, mode):
    s.reset_input_buffer()
    s.write(bytes([0x53, 0, 2, 0, p, mode]))
    time.sleep(0.02)
    r = s.read(2)
    if r != b"OK":
        raise SystemExit(f"pin {p} mode {mode}: {r!r}")


def show(modes):
    for p, m in zip(PINS, modes):
        pin(p, m)


t_end = time.time() + float(sys.argv[2])
while time.time() < t_end:
    for name, modes in STATES:
        show(GAP)
        time.sleep(1.0)
        show(modes)
        print("state", name, flush=True)
        time.sleep(3.0)
pin(0, 0xFF)
print("back to cycle", flush=True)
s.close()
