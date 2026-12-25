"""Ask the usbtest app to reboot into boot2 USB IAP (handshake, then cmd 0x21). usage: PORT"""
import sys
import time

import serial

s = serial.Serial(sys.argv[1], 2000000, timeout=1)
time.sleep(0.1)
s.reset_input_buffer()
s.write(b"\x55" * 16)
print("handshake", s.read(2))
s.write(bytes([0x21, 0, 0, 0]))
print("reset", s.read(2))
