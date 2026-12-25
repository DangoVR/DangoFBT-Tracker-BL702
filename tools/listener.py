"""Capture a DangoFBT M0sense listener to stdout. Send diagnostics to stderr."""
import argparse
import csv
import statistics
import sys
import time

HEADER = "host_s,number,device_us,id,type,seq,rssi_dbm,body_bytes,motion"


def summarize(stream):
    """Summarize one continuous capture. Device time and record IDs wrap."""
    rows = csv.reader(stream)
    if next(rows, None) != HEADER.split(","):
        raise ValueError("Expected a listener CSV header")
    last_number = last_us = None
    elapsed = 0
    devices = {}
    for _, number, stamp, tracker, kind, seq, rssi, _, motion in rows:
        number, stamp = int(number), int(stamp)
        if last_number is not None:
            if number != (last_number + 1) & 0xffffffff:
                raise ValueError(f"Capture discontinuity {last_number} -> {number}")
            elapsed += (stamp - last_us) & 0xffffffff
        last_number, last_us = number, stamp
        device = devices.setdefault(int(tracker), {})
        kind = int(kind)
        if kind == 241:
            device["pong"] = device.get("pong", 0) + 1
            continue
        channel = "ping" if kind == 240 else "data"
        seq = int(seq)
        previous = device.get(channel)
        if previous is not None and (seq - previous) % 256 != 1:
            device[channel + "_gaps"] = device.get(channel + "_gaps", 0) + 1
        device[channel] = seq
        device.setdefault(channel + "_rssi", []).append(int(rssi))
        if int(motion):
            device.setdefault("motion", []).append(elapsed)
    if not elapsed:
        raise ValueError("Need at least two observations with distinct timestamps")
    print(f"{elapsed/1e6:.3f} s on air. RSSI in dBm, motion gaps in ms.")
    print(" ID  motion/s  p99 gap  max gap    data  breaks  dBm   ping  breaks  dBm  pong")
    for tracker, dev in sorted(devices.items()):
        motion = dev.get("motion", [])
        gaps = sorted((b - a) / 1000 for a, b in zip(motion, motion[1:]))
        line = f"{tracker:3}  {len(motion)*1e6/elapsed:8.2f}"
        line += f"  {gaps[int(.99*(len(gaps)-1))]:7.2f}  {gaps[-1]:7.2f}" if gaps else "        -        -"
        for channel in ("data", "ping"):
            samples = dev.get(channel + "_rssi", [])
            level = f"{statistics.median(samples):g}" if samples else "-"
            line += f"  {len(samples):6}  {dev.get(channel + '_gaps', 0):6}  {level:>3}"
        print(f"{line}  {dev.get('pong', 0):4}")


def capture(port, seconds):
    import serial

    with serial.Serial(port, 115200, timeout=0.05, write_timeout=1) as device:
        device.dtr = True
        time.sleep(0.25)
        device.reset_input_buffer()
        device.write(b"info\n")
        status = device.read(512)
        if not status.startswith(b"@S listener rx-only "):
            raise SystemExit(f"No listener response on {port}")
        print(status.decode().strip(), file=sys.stderr)
        device.write(b"start\n")
        start = time.monotonic()
        carry = b""
        previous = None
        print(HEADER)
        try:
            while seconds is None or time.monotonic() - start < seconds:
                chunk = device.read(1)
                if not chunk:
                    continue
                chunk += device.read(device.in_waiting)
                stamp = time.monotonic()
                *lines, carry = (carry + chunk).split(b"\n")
                for line in lines:
                    fields = line.split()
                    if fields[:1] == [b"@S"]:
                        print(line.decode().strip(), file=sys.stderr)
                        continue
                    if len(fields) != 9 or fields[0] != b"@P":
                        raise SystemExit(f"Malformed listener output {line!r}")
                    values = list(map(int, fields[1:]))
                    if previous is not None and values[0] != (previous + 1) & 0xffffffff:
                        print(f"Capture discontinuity {previous} -> {values[0]}", file=sys.stderr)
                    previous = values[0]
                    print(f"{stamp:.6f}", *values, sep=",")
        except KeyboardInterrupt:
            pass
        finally:
            device.write(b"stop\n")
            end = time.monotonic() + 1
            while time.monotonic() < end:
                carry += device.read(1024)
                if b"@S listener rx-only " in carry and b"\n" in carry.split(b"@S listener rx-only ")[-1]:
                    print(carry[carry.rindex(b"@S listener rx-only "):].decode().strip(), file=sys.stderr)
                    break
            else:
                print("No stop response", file=sys.stderr)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("port", nargs="?", help="listener CDC port")
    source.add_argument("--summary", type=argparse.FileType("r"), help="read a saved CSV instead of opening USB")
    parser.add_argument("--seconds", type=float, help="default is to run until Ctrl-C")
    args = parser.parse_args()
    if args.summary:
        if args.seconds is not None:
            parser.error("--seconds applies to live captures only")
        try:
            summarize(args.summary)
        except ValueError as error:
            parser.error(str(error))
    else:
        capture(args.port, args.seconds)
