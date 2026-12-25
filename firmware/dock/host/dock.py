#!/usr/bin/env -S uv run
# /// script
# requires-python = ">=3.11"
# dependencies = ["hidapi>=0.14"]
# ///
"""DangoFBT-Dock control. Active testing resets the selected Trackers."""
import argparse
import struct
import sys
import time

from protocol import ACTIONS, Dock, devices, load_profile
from topology import PATHS, topology


def mask(value):
    if value.upper() in [f"P{i}" for i in range(1, 9)]:
        return 1 << (int(value[1]) - 1)
    number = int(value, 0)
    if not 1 <= number <= 255:
        raise ValueError("expected P1–P8 or 0x01–0xff")
    return number


def show_slots(dock, with_usb=False):
    status = dock.status()
    if status["swd"]:
        print(f'SWD armed on {status["swd"]:#04x}')
        return
    orientations = dock.orientation()
    usb = topology(dock.serial) if with_usb else None
    have_times = any(a != 65535 or b != 65535 for _, a, b in orientations)
    print("slot  USB  SBU  orientation" + ("       rise us (SBU1/2)" if have_times else ""))
    for i, (orientation, a, b) in enumerate(orientations):
        levels = "".join(str((status[k] >> i) & 1) for k in ("sbu1", "sbu2"))
        name = orientation or {"11": "unknown", "00": "no SBU high"}.get(levels, "one low")
        if levels == "00" and usb is not None:
            name = "USB present" if usb[i] else "empty"
        if status["default"] & (1 << i):
            name = "normal (default)"
        print(f"P{i+1}    {PATHS[i]}  {levels}   {name:18}", end="")
        if have_times:
            times = f"{a}/{b}" if max(a, b) < 65535 else "-"
            print(f"{times:12}", end="")
        if usb and usb[i]:
            print(*usb[i][2:4], end="")
        print()
    if usb and usb[8]:
        print("RX    4", *usb[8][2:4])


def matches_usb(node, profile, mode):
    vid, pid, product = profile[mode + "_usb"]
    return (node is not None and node[:2] == (vid, pid)
            and (node[2] == product or node[2] in profile.get(mode + "_usb_aliases", ())))


def wait_usb(dock, profile, mode, selected, previous):
    deadline = time.monotonic() + 8
    while time.monotonic() < deadline:
        current = topology(dock.serial)
        pending = []
        for i, node in enumerate(current[:8]):
            if not selected & (1 << i):
                if node != previous[i]:
                    raise RuntimeError(f"unselected P{i+1} changed enumeration")
            elif not matches_usb(node, profile, mode) or node == previous[i]:
                pending.append(f"P{i+1}")
        if not pending:
            print(mode, [(f"P{i+1}", n[2], n[3]) for i, n in enumerate(current[:8])
                         if selected & (1 << i)])
            return current
        time.sleep(0.15)
    raise TimeoutError(f"no {mode} enumeration at {pending}")


def roundtrip(dock, profile, selected):
    if profile["interface"] != "reset-isp" or not all(k in profile for k in ("app_usb", "isp_usb")):
        raise ValueError("roundtrip requires a reset-isp profile with both USB identities")
    before = topology(dock.serial)
    for i, dev in enumerate(before[:8]):
        if selected & (1 << i) and not matches_usb(dev, profile, "app"):
            raise RuntimeError(f"P{i+1} must start in the matching application")
    dock.run(profile, "isp", selected)
    try:
        wait_usb(dock, profile, "isp", selected, before)
    finally:
        dock.run(profile, "app", selected)
    after = wait_usb(dock, profile, "app", selected, before)
    if any(dev and dev[3] != after[i][3] for i, dev in enumerate(before[:8]) if selected & (1 << i)):
        raise RuntimeError("application serial changed")
    print("Round trip passed")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--serial")
    p.add_argument("--profile", default="bl702", help="bl702, swd or path to TOML")
    subs = p.add_subparsers(dest="cmd", required=True)
    for name in ("list", "info", "status", "map", "vio", "apply", "identify", "release", "reboot", "uf2"):
        subs.add_parser(name)
    for name in (*ACTIONS, "roundtrip", "arm-swd", "normal", "reversed"):
        help_text = {"detect": "Reset selected Trackers to measure SBU orientation",
                     "roundtrip": "Enter ROM ISP and return to the app, checking USB paths",
                     "normal": "Map SBU1 to reset and SBU2 to ISP",
                     "reversed": "Map SBU2 to reset and SBU1 to ISP"}.get(name)
        subs.add_parser(name, help=help_text, description=help_text).add_argument(
            "mask", type=mask, help="P1–P8 or nonzero slot mask (e.g. 0x03)")
    subs.add_parser("led").add_argument("rgb", help="RRGGBB")
    subs.add_parser("record").add_argument("measured_mv", type=int)
    args = p.parse_args()
    cmd = args.cmd
    if cmd == "list":
        for dev in devices():
            print(dev["serial_number"], dev["product_string"])
        return
    profile = load_profile(args.profile)
    dock = Dock(args.serial)
    try:
        if cmd == "info":
            major, minor, patch, pcb, count, frames, caps = dock.request(1)
            print(f"{dock.serial} v{major}.{minor}.{patch} PCB{pcb}, {count} slots, "
                  f"{frames} frames, capabilities {caps:#04x}")
        elif cmd in ("status", "map"):
            print(dock.serial, dock.status())
            show_slots(dock, cmd == "map")
        elif cmd in ("apply", "vio", "record"):
            if cmd == "apply":
                dock.request(0x21, data=struct.pack("<H", profile["vio_mv"]))
                time.sleep(0.02)
            if cmd == "record":
                dock.request(0x22, data=struct.pack("<H", args.measured_mv))
            data = dock.request(0x20)
            keys = "requested_mv dac nominal_mv eeprom startup ready fault power_down eeprom_pd"
            print(dict(zip(keys.split(), struct.unpack_from("<5H4B", data))))
            if len(data) >= 18:
                reference, measured = struct.unpack_from("<HH", data, 14)
                if measured:
                    print(f"TP1 recorded {measured} mV at nominal {reference} mV "
                          f"(offset {measured-reference:+} mV)")
        elif cmd in ACTIONS:
            if cmd == "detect":
                print(f"Active orientation test resets slots {args.mask:#04x}", flush=True)
            dock.run(profile, cmd, args.mask)
            show_slots(dock)
        elif cmd == "roundtrip":
            roundtrip(dock, profile, args.mask)
        elif cmd == "arm-swd":
            if profile["interface"] != "swd":
                raise ValueError("select an SWD profile for a compatible target")
            dock.request(0x17, args.mask, struct.pack("<H", profile["vio_mv"]))
            print("SWD armed for five seconds. Start OpenOCD now.")
        elif cmd in ("normal", "reversed"):
            if profile["interface"] != "reset-isp":
                raise ValueError("manual mapping is for reset-isp only")
            dock.request(0x14, args.mask, bytes([args.mask if cmd == "reversed" else 0]))
            show_slots(dock)
        elif cmd == "led":
            dock.request(0x30, data=bytes.fromhex(args.rgb))
        else:
            dock.request({"identify": 0x31, "release": 0x15, "reboot": 0x40, "uf2": 0x41}[cmd])
    finally:
        dock.device.close()


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError, ValueError, KeyError, struct.error) as exc:
        sys.exit(str(exc))
