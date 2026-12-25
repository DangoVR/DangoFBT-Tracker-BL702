"""Time a DangoFBT console's `uptime` against the host clock (min-RTT samples).
usage: uptime_ppm.py PORT SECONDS   -> device clock error in ppm vs host"""
import re, sys, time, serial
s = serial.Serial(sys.argv[1], 115200, timeout=0); s.dtr = True; time.sleep(0.5); s.read(65536)
def up():
    res = []
    for _ in range(20):
        s.reset_input_buffer(); time.sleep(0.05); t0 = time.perf_counter(); s.write(b"uptime\n"); buf = b""
        while time.perf_counter() - t0 < 1:
            buf += s.read(256)
            m = re.search(rb"Uptime: (?:(\d+)\.)?(\d+):(\d+):(\d+)\.(\d+),(\d+)", buf)
            if m: break
        t1 = time.perf_counter()
        if m:
            d,h,mi,se,ms,us = (int(x or 0) for x in m.groups())
            dev = ((d*24+h)*60+mi)*60+se + ms/1e3 + us/1e6
            res.append((t1-t0, (t0+t1)/2, dev))
    res.sort(); return res[0]
a = up(); time.sleep(float(sys.argv[2])); b = up()
ppm = ((b[2]-a[2])/(b[1]-a[1]) - 1)*1e6
print(f"device vs host: {ppm:+.0f} ppm over {b[1]-a[1]:.1f} s (best RTT {a[0]*1e3:.1f}/{b[0]*1e3:.1f} ms)")
