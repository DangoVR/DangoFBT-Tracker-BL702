"""DangoFBT-Dock HID transport and profile compiler. No flashing protocol here."""
import secrets
import struct
import time
import tomllib
from pathlib import Path

VID, PID = 0xCAFE, 0x7023
PRODUCT = "DangoFBT-Dock"
HEADER = struct.Struct("<6BH")
ERROR = ("ok", "invalid command", "invalid mask", "invalid VIO", "DAC offline",
         "DAC readback failed", "target absent", "orientation unknown", "busy",
         "timeout or release", "signal fault", "calibration write failed")
ACTIONS = {"reset": 0x10, "isp": 0x11, "app": 0x12, "detect": 0x13}
LEVELS = ("idle", "reset", "isp", "both")


def load_profile(name):
    path = Path(name) if name.endswith(".toml") else Path(__file__).parent / "profiles" / (name + ".toml")
    profile = tomllib.loads(path.read_text())
    if profile["interface"] not in ("reset-isp", "swd") or not 1800 <= profile["vio_mv"] <= 3000:
        raise ValueError("unsupported profile interface or voltage")
    if profile["interface"] == "reset-isp":
        for action in ("reset", "isp", "app"):
            compile_action(profile, action)
    return profile


def compile_action(profile, action):
    if profile["interface"] != "reset-isp":
        raise ValueError("this command requires a reset-isp profile")
    if action == "detect":
        if not 1 <= profile["detect_hold_ms"] <= 250:
            raise ValueError("invalid discharge time")
        if not 0 <= profile["fast_max_us"] < profile["slow_min_us"] < 4096:
            raise ValueError("invalid orientation thresholds")
        return struct.pack("<HHH", profile["detect_hold_ms"], profile["fast_max_us"],
                           profile["slow_min_us"])
    frames = profile[action]
    if not 1 <= len(frames) <= 3 or any(not 1 <= ms <= 250 for _, ms in frames):
        raise ValueError("expected 1–3 frames of 1–250 ms")
    return b"".join(struct.pack("<BH", LEVELS.index(level), ms) for level, ms in frames)


def legacy_dock(dev):
    # PCB3 firmware before the rename used "<manufacturer> Dock". The
    # development VID/PID is shared, so also check the HID and RP2350 ID.
    vendor = dev.get("manufacturer_string")
    serial = dev.get("serial_number") or ""
    return (bool(vendor) and dev.get("product_string") == f"{vendor} Dock"
            and dev.get("release_number") == 0x0100 and dev.get("interface_number") == 0
            and (dev.get("usage_page"), dev.get("usage")) in ((0xff00, 1), (0, 0))
            and len(serial) == 16 and all(c in "0123456789abcdefABCDEF" for c in serial))


def devices():
    import hid
    return [d for d in hid.enumerate(VID, PID) if d.get("product_string") == PRODUCT or legacy_dock(d)]


def check(status):
    if status:
        raise RuntimeError(ERROR[status] if status < len(ERROR) else f"error {status}")


class Dock:
    def __init__(self, serial=None):
        import hid
        found = [d for d in devices() if not serial or d["serial_number"] == serial]
        if len(found) != 1:
            raise RuntimeError(f"expected one Dock, found {len(found)}. Use list and --serial")
        self.serial = found[0]["serial_number"]
        self.device = hid.device()
        self.device.open_path(found[0]["path"])
        self.seq = secrets.randbits(8)
        if found[0]["product_string"] != PRODUCT:
            # Confirm the legacy protocol before allowing any control operation.
            try:
                info = self.request(1)
                if len(info) != 7 or info[0] != 1 or info[3:6] != bytes((3, 8, 3)):
                    raise RuntimeError("unrecognized Dock firmware")
            except Exception:
                self.device.close()
                raise

    def request(self, op, mask=0, data=b""):
        self.seq = (self.seq + 1) & 255
        header = HEADER.pack(1, op, self.seq, mask, 0, 0, len(data))
        packet = (header + data).ljust(64, b"\0")
        if len(packet) != 64:
            raise ValueError("oversize request")
        # Retry byte-identical timed requests. Never retry a flash write or reboot.
        for _ in range(2 if op in ACTIONS.values() else 1):
            self.device.write(b"\0" + packet)
            end = time.monotonic() + 0.5
            while time.monotonic() < end:
                r = bytes(self.device.read(64, 100))
                if len(r) != 64 or r[:5] != packet[:5]:
                    continue
                length = int.from_bytes(r[6:8], "little")
                if length > 56:
                    raise RuntimeError("invalid reply length")
                check(r[5])
                return r[8:8+length]
        raise TimeoutError(f"no Dock reply for opcode {op:#x}")

    def status(self):
        fields = ("present known reversed busy reset isp sbu1 sbu2 dir1 dir2 "
                  "dac nominal_mv uptime_ms errors swd default").split()
        return dict(zip(fields, struct.unpack("<10BHHIIBB", self.request(2)), strict=True))

    def orientation(self):
        data = self.request(5)
        known, reversed_mask = data[:2]
        rise = struct.unpack_from("<16H", data, 2) if len(data) == 34 else [65535] * 16
        return [(None if not known & (1 << i) else
                 ("reversed" if reversed_mask & (1 << i) else "normal"),
                 rise[i], rise[i+8]) for i in range(8)]

    def run(self, profile, action, mask):
        self.sequence(ACTIONS[action], mask, profile["vio_mv"], compile_action(profile, action))

    def sequence(self, opcode, mask, mv, frames):
        token = secrets.token_bytes(4)
        data = token + struct.pack("<H", mv) + frames
        self.request(opcode, mask, data)
        end = time.monotonic() + 1.2
        while time.monotonic() < end:
            time.sleep(0.01)
            reply = self.request(0x16)
            if reply[:4] != token:
                raise RuntimeError("another operation replaced this result")
            if reply[4] != 8:
                check(reply[4])
                return
        raise TimeoutError("sequence completion timed out")
