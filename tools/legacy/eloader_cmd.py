"""Send one raw eflash-loader command and print the reply. usage: eloader_cmd.py PORT HEXCMD [HEXPAYLOAD]"""
import sys, time, serial
port, cmd = sys.argv[1], int(sys.argv[2], 16)
payload = bytes.fromhex(sys.argv[3]) if len(sys.argv) > 3 else b""
ln = len(payload).to_bytes(2, "little")
cks = (sum(ln) + sum(payload)) & 0xFF
s = serial.Serial(port, 2000000, timeout=0.5)
s.reset_input_buffer()
s.write(bytes([cmd, cks]) + ln + payload)
time.sleep(0.3)
print("reply:", s.read(256).hex())
s.close()
