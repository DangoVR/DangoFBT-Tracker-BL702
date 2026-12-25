#!/usr/bin/env python3
"""Read the DangoFBT-Receiver HID stream and report per-tracker record rates.

usage: uv run --with hidapi hid_read.py [SECONDS] [SERIAL]

Each 64-byte input report carries four 16-byte records: byte 0 = type,
byte 1 = tracker id for tracker stream types. 255 = id/address
registration, 251 = command ack, 0xF8 = padding.
"""
import collections
import sys
import time

import hid

VID, PID = 0x1209, 0x7690
secs = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0
serial = sys.argv[2] if len(sys.argv) > 2 else None

devs = [d for d in hid.enumerate(VID, PID) if serial is None or d["serial_number"] == serial]
if len(devs) != 1:
    sys.exit(f"expected one HID receiver with serial {serial}: "
             f"{[(d['product_string'], d['serial_number']) for d in hid.enumerate(VID, PID)]}")
serial = devs[0]["serial_number"]
print(f"device: {devs[0]['manufacturer_string']} / {devs[0]['product_string']} / {serial}")

h = hid.device()
h.open_path(devs[0]["path"])
h.set_nonblocking(False)

counts = collections.Counter()      # (tracker id, type) -> records
addrs = {}                          # id -> address
other = collections.Counter()
bad_len = reports = 0
first_seen, last_seen, max_gap = {}, {}, collections.defaultdict(float)
quat_sample = {}

t0 = time.monotonic()
end = t0 + secs
while time.monotonic() < end:
    r = h.read(64, 200)
    if not r:
        continue
    now = time.monotonic()
    reports += 1
    if len(r) != 64:
        bad_len += 1
        continue
    for i in range(0, 64, 16):
        rec = bytes(r[i:i + 16])
        typ, tid = rec[0], rec[1]
        if typ == 0xFF:
            addrs[tid] = rec[2:8].hex()
        elif typ <= 7:
            counts[(tid, typ)] += 1
            if tid in last_seen:
                max_gap[tid] = max(max_gap[tid], now - last_seen[tid])
            first_seen.setdefault(tid, now)
            last_seen[tid] = now
            if typ in (1, 2, 4):
                quat_sample[tid] = (typ, rec.hex())
        else:
            other[typ] += 1
h.close()
el = time.monotonic() - t0

print(f"{reports} reports in {el:.1f}s ({reports / el:.0f}/s), bad length {bad_len}")
print("registered:", ", ".join(f"id{k}={v}" for k, v in sorted(addrs.items())) or "none")
ids = sorted({k[0] for k in counts})
total = 0
for tid in ids:
    per = {t: c for (i, t), c in counts.items() if i == tid}
    n = sum(per.values())
    total += n
    motion = sum(c for t, c in per.items() if t in (1, 2, 4))
    types = " ".join(f"t{t}:{c}" for t, c in sorted(per.items()))
    print(f"  id{tid}: {n / el:6.1f} rec/s  motion {motion / el:6.1f}/s  "
          f"max gap {max_gap[tid] * 1000:5.0f} ms  [{types}]")
    if tid in quat_sample:
        print(f"        last type {quat_sample[tid][0]}: {quat_sample[tid][1]}")
print(f"total tracker records {total / el:.1f}/s; other types: "
      + (", ".join(f"0x{t:02X}:{c}" for t, c in sorted(other.items())) or "none"))
