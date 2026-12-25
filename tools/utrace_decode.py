"""Decode usbtest's trace ring. usage: utrace_decode.py DUMP TOTAL_IDX [LAST_N]"""
import struct
import sys

N = 1024
raw = open(sys.argv[1], "rb").read()
total = int(sys.argv[2])
last = int(sys.argv[3]) if len(sys.argv) > 3 else 200
ev = [struct.unpack_from("<IBBHII", raw, i * 16) for i in range(N)]
start = max(0, total - min(N, last))
names = {1: "ISR", 2: "IN_DONE", 3: "OUT_DONE", 4: "start_read", 5: "start_write", 6: "SETUP",
         0x10: "bulk_out", 0x11: "recv_ret", 0x12: "send", 0x13: "send_done", 0x14: "event",
         0x15: "bulk_in", 0x16: "sync", 7: "IN_SPUR", 8: "OUT_SPUR", 9: "OUT_BUSY"}
INT = {5: "SETUP", 7: "EP0IN", 9: "EP0OUT", 11: "EP1", 13: "EP2", 15: "EP3", 27: "REND", 1: "RESET"}
prev_t = None
for i in range(start, total):
    t, tag, ep, seq, a, b = ev[i % N]
    dt = 0 if prev_t is None else (t - prev_t) & 0xFFFFFFFF
    prev_t = t
    nm = names.get(tag, hex(tag))
    if tag == 1:
        bits = ",".join(v for k, v in INT.items() if a & (1 << k))
        extra = f"int={a:#010x}[{bits}] sts_after={b:#010x}"
    elif tag == 3:
        extra = f"ep{ep} rx_count={a & 0xffff} xfer_len_before={a >> 16} epcfg={b:#010x}"
    elif tag == 2:
        extra = f"ep{ep} xfer_len={a & 0xffff} fifo={a >> 16:#06x} epcfg={b:#010x}"
    elif tag == 4:
        extra = f"ep{ep} len={a & 0xffff} fifo_hi={a >> 16:#06x} epcfg_before={b:#010x}"
    elif tag == 5:
        extra = f"ep{ep} len={a & 0xffff} fifo={a >> 16:#06x} epcfg_before={b:#010x}"
    elif tag == 6:
        extra = f"bmReq={a & 0xff:#04x} bReq={(a >> 8) & 0xff:#04x} wValue={a >> 16:#06x} wLength={b & 0xffff} wIndex={b >> 16}"
    elif tag == 0x10:
        extra = f"nbytes={a & 0xffff}{' (sync-drop)' if a >> 31 else ''} rx_len={b & 0xffff} busy={(b >> 16) & 1} hs={(b >> 17) & 1}"
    elif tag == 0x11:
        extra = f"rx_len={a} expect={b}{'  <-- MISMATCH' if a != b else ''}"
    elif tag == 0x12:
        extra = f"len={a} data={b:#010x}"
    else:
        extra = f"a={a:#x} b={b:#x}"
    print(f"{i:6d} +{dt:7d}us {nm:11s} {extra}")
