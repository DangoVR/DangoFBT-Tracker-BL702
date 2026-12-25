"""Log several CDC consoles at once. usage: cdc_multi.py SECONDS OUTDIR NAME=PORT[:SEND] ...

Each port is opened with DTR set; SEND (optional, \\n allowed) is written once after 0.5 s.
Output goes to OUTDIR/NAME.log.
"""
import sys
import threading
import time

import serial

secs, outdir = float(sys.argv[1]), sys.argv[2]


def run(name, port, send):
    try:
        s = serial.Serial(port, 115200, timeout=0.2)
    except Exception as e:  # noqa: BLE001
        print(f"{name}: open failed: {e}")
        return
    s.dtr = True
    end = time.time() + secs
    sent = not send
    t0 = time.time()
    with open(f"{outdir}/{name}.log", "wb") as f:
        while time.time() < end:
            if not sent and time.time() - t0 > 0.5:
                s.write(send.encode().decode("unicode_escape").encode())
                sent = True
            try:
                d = s.read(4096)
            except Exception as e:  # noqa: BLE001
                f.write(f"\n<<read error {e}>>\n".encode())
                break
            if d:
                f.write(d)
    s.close()


threads = []
for a in sys.argv[3:]:
    name, rest = a.split("=", 1)
    port, _, send = rest.partition(":")
    t = threading.Thread(target=run, args=(name, port, send))
    t.start()
    threads.append(t)
for t in threads:
    t.join()
