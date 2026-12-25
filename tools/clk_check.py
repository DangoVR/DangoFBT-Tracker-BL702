"""Measure a BL702S board's clocks through the flasher_bl702s app (cmds 0x56/0x57).

usage: clk_check.py PORT [HF_SECONDS] [LF_SECONDS]

HF: mtime (1 MHz from XTAL 32M -> DLL144M -> BCLK/72) against the host monotonic clock.
    Only low-RTT samples are used, then a least-squares fit gives the XTAL error in ppm.
LF: the HBN RTC counts f32k. It is run from RC32K, then from XTAL32K (powered up first), and timed against
    mtime. The original f32k select and XTAL32K power state are restored at the end."""
import struct
import sys
import time

import serial

port = sys.argv[1]
hf_secs = float(sys.argv[2]) if len(sys.argv) > 2 else 60
lf_secs = float(sys.argv[3]) if len(sys.argv) > 3 else 30

s = serial.Serial(port, 2000000, timeout=0.5)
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
s.reset_input_buffer()


def snap():
    t0 = time.perf_counter()
    s.write(bytes([0x56, 0, 0, 0]))
    r = s.read(4 + 44)
    t1 = time.perf_counter()
    if r[:2] != b"OK" or len(r) != 48:
        raise SystemExit(f"snapshot reply {r!r}")
    w = struct.unpack("<11I", r[4:])
    return (t0 + t1) / 2, t1 - t0, w


def f32k(mode):
    s.write(bytes([0x57, 0, 1, 0, mode]))
    r = s.read(2)
    if r != b"OK":
        raise SystemExit(f"f32k mode {mode}: {r!r}")


def mt(w):
    return w[0] | (w[1] << 32)


def rtc(w):
    return w[2] | ((w[3] & 0xFF) << 32)


def capcode_trim(slot3, slot5):
    for word, shift, name in ((slot3, 25, "slot2"), (slot3, 9, "slot1"), (slot5, 25, "slot0")):
        t = (word >> shift) & 0x7F
        if t & 1:
            return f"{t >> 1} ({name})"
    return "none programmed"


_, _, w = snap()
hbn_glb, xt32, xcfg, clk0 = w[5], w[6], w[7], w[8]
print(f"HBN_CTL {w[4]:#010x}  HBN_GLB {hbn_glb:#010x} (root_sel {hbn_glb & 3}, f32k_sel {(hbn_glb >> 3) & 3})")
print(f"HBN_XTAL32K {xt32:#010x} (pu {(xt32 >> 19) & 1}, pu_buf {(xt32 >> 18) & 1}, capbank {(xt32 >> 11) & 0x3F})")
print(f"AON_XTAL_CFG {xcfg:#010x} (capcode in {(xcfg >> 22) & 0x3F}, out {(xcfg >> 16) & 0x3F}, rdy_sel {(xcfg >> 30) & 3})")
print(f"GLB_CLK_CFG0 {clk0:#010x}")
print(f"efuse capcode trim: {capcode_trim(w[9], w[10])}  (slot3_w3 {w[9]:#010x}, slot5_w3 {w[10]:#010x})")

# --- HF crystal vs host clock
samples = []
t_end = time.perf_counter() + hf_secs
while time.perf_counter() < t_end:
    t, rtt, w = snap()
    samples.append((t, rtt, mt(w)))
    time.sleep(0.02)
rtts = sorted(x[1] for x in samples)
cut = rtts[len(rtts) // 5]
good = [x for x in samples if x[1] <= cut]
t0, m0 = good[0][0], good[0][2]
xs = [x[0] - t0 for x in good]
ys = [(x[2] - m0) / 1e6 for x in good]
n = len(xs)
mx, my = sum(xs) / n, sum(ys) / n
slope = sum((a - mx) * (b - my) for a, b in zip(xs, ys)) / sum((a - mx) ** 2 for a in xs)
res = max(abs((b - my) - slope * (a - mx)) for a, b in zip(xs, ys))
print(f"HF: {(slope - 1) * 1e6:+.1f} ppm vs host over {xs[-1]:.0f} s "
      f"({n}/{len(samples)} samples, RTT <= {cut * 1e3:.2f} ms, max residual {res * 1e6:.0f} us)")


# --- LF: RC32K then XTAL32K, timed against the host clock (independent of the app's mtime setup)
def fit(samples):
    rtts = sorted(x[1] for x in samples)
    cut = rtts[len(rtts) // 5]
    good = [x for x in samples if x[1] <= cut]
    t0, v0 = good[0][0], good[0][2]
    xs = [x[0] - t0 for x in good]
    ys = [x[2] - v0 for x in good]
    n = len(xs)
    mx, my = sum(xs) / n, sum(ys) / n
    return sum((a - mx) * (b - my) for a, b in zip(xs, ys)) / sum((a - mx) ** 2 for a in xs), xs[-1]


def lf_rate(label):
    samples, samples_mt = [], []
    t_end = time.perf_counter() + lf_secs
    while time.perf_counter() < t_end:
        t, rtt, w = snap()
        samples.append((t, rtt, rtc(w)))
        samples_mt.append((t, rtt, mt(w)))
        time.sleep(0.02)
    hz, span = fit(samples)
    mt_rate, _ = fit(samples_mt)
    print(f"LF {label}: {hz:.2f} Hz vs host ({(hz / 32768 - 1) * 1e6:+.0f} ppm vs 32768, over {span:.0f} s); "
          f"vs app mtime {hz / mt_rate * 1e6:.2f} Hz")
    return hz


def peek(*addrs):
    s.write(bytes([0x58, 0, 4 * len(addrs), 0]) + struct.pack(f"<{len(addrs)}I", *addrs))
    r = s.read(4 + 4 * len(addrs))
    if r[:2] != b"OK":
        raise SystemExit(f"peek reply {r!r}")
    return struct.unpack(f"<{len(addrs)}I", r[4:])


dll, cpu_clk, aon_rf = peek(0x40000200, 0x40000090, 0x4000F880)
print(f"GLB_DLL {dll:#010x} (refclk_sel {(dll >> 28) & 1})  GLB_CPU_CLK_CFG {cpu_clk:#010x} "
      f"(rtc_div {cpu_clk & 0x1FFFF}, rtc_en {(cpu_clk >> 18) & 1}, rtc_sel {(cpu_clk >> 19) & 1})  "
      f"AON_RF_TOP_AON {aon_rf:#010x}")


orig_sel = (hbn_glb >> 3) & 3
orig_pu = (xt32 >> 19) & 1
try:
    f32k(0)
    time.sleep(0.2)
    lf_rate("RC32K  ")
    f32k(2)  # power the crystal, keep RC32K selected while it starts
    time.sleep(2.0)
    f32k(3)
    time.sleep(0.5)
    lf_rate("XTAL32K")
finally:
    f32k((1 if orig_sel == 1 else 0) | (2 if orig_pu else 0))
    _, _, w = snap()
    print(f"restored: f32k_sel {(w[5] >> 3) & 3}, xtal32k pu {(w[6] >> 19) & 1}")
s.close()
