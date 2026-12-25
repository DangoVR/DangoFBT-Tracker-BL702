"""Locate the Dock by its HID serial and resolve ports relative to U10."""
import plistlib
import subprocess
import sys
from pathlib import Path

from protocol import VID, PID

PATHS = ("2.4", "2.1", "2.3", "2.2", "1.4", "1.1", "1.3", "1.2", "4")


def mac_devices():
    tree = plistlib.loads(subprocess.check_output(["ioreg", "-p", "IOUSB", "-a", "-l", "-w0"]))

    def walk(node):
        if "idVendor" in node:
            loc = f'{node["locationID"]:08x}'
            path = (loc[:2], *loc[2:].rstrip("0"))
            yield path, (node["idVendor"], node["idProduct"], node.get("USB Product Name", ""),
                         node.get("USB Serial Number", ""), node["IORegistryEntryID"])
        for child in node.get("IORegistryEntryChildren", ()):
            yield from walk(child)

    return dict(walk(tree))


def linux_devices():
    result = {}
    for device in Path("/sys/bus/usb/devices").glob("*-*"):
        if ":" in device.name:
            continue
        bus, ports = device.name.split("-", 1)
        def attr(key):
            p = device / key
            return p.read_text().strip() if p.exists() else ""
        try:
            result[(bus, *ports.split("."))] = (int(attr("idVendor"), 16), int(attr("idProduct"), 16),
                                                  attr("product"), attr("serial"), attr("devnum"))
        except (OSError, ValueError):
            continue  # Disappeared during enumeration.
    return result


def topology(serial):
    if sys.platform == "darwin":
        nodes = mac_devices()
    elif sys.platform.startswith("linux"):
        nodes = linux_devices()
    else:
        raise RuntimeError("USB path lookup currently supports macOS and Linux")
    probes = [k for k, v in nodes.items() if v[:2] == (VID, PID) and v[3] == serial]
    if len(probes) != 1 or probes[0][-1] != "3":
        raise RuntimeError("cannot identify the Dock root hub")
    root = probes[0][:-1]
    return [nodes.get(root + tuple(path.split("."))) for path in PATHS]
