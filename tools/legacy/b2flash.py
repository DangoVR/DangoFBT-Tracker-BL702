"""Minimal Bouffalo eflash-loader client for our BL702 boot2 USB IAP (and the ROM-loaded loader).

usage: b2flash.py PORT [--erase START END] [--write ADDR FILE] [chunk=N] [retry] [nohash] [-v]
                   [--allow-boot2] [--reset | --por]
Handshake uses one short sync packet (works with any boot2 build). Commands follow the
loader framing: cmd(1) chk(1, 0 = unchecked) len(2 LE) payload; replies 'OK'[len data] or 'FL'+err.
"""
import hashlib
import struct
import sys
import time

import serial


def open_port(port):
    s = serial.Serial(port, 2000000, timeout=1)
    time.sleep(0.1)
    s.reset_input_buffer()
    return s


def handshake(s):
    s.write(b"\x55" * 16)
    ack = s.read(2)
    if ack != b"OK":
        raise SystemExit(f"handshake failed: {ack!r}")


VERBOSE = "-v" in sys.argv


def cmd(s, cid, payload=b"", want_data=False, timeout=5.0):
    s.timeout = timeout
    t0 = time.time()
    s.write(bytes([cid, 0]) + struct.pack("<H", len(payload)) + payload)
    head = s.read(2)
    dt = (time.time() - t0) * 1000
    if VERBOSE:
        extra = payload[:4].hex() if payload else ""
        print(f"  cmd 0x{cid:02x} [{extra}] len {len(payload)} -> {head!r} in {dt:.1f} ms; pending {s.in_waiting}")
    if head == b"FL":
        err = s.read(2)
        raise RuntimeError(f"cmd 0x{cid:02x} failed: {err.hex()}")
    if head != b"OK":
        raise RuntimeError(f"cmd 0x{cid:02x}: unexpected reply {head!r} after {dt:.0f} ms")
    if not want_data:
        return b""
    n = struct.unpack("<H", s.read(2))[0]
    return s.read(n)


def fill_image_hash(data):
    """The SDK build leaves a 0xdeadbeef placeholder in the BL702 boot header's SHA-256 field;
    BLFlashCommand fills it at flash time and boot2 checks it. Header (176 B): img_len @0x78,
    img_start @0x80, sha256 @0x84..0xA3, crc32(header[0:0xAC]) @0xAC."""
    import zlib

    if "nohash" in sys.argv or data[:4] != b"BFNP" or data[0x84:0x88] != b"\xef\xbe\xad\xde":
        return data
    img_len, = struct.unpack_from("<I", data, 0x78)
    img_start, = struct.unpack_from("<I", data, 0x80)
    out = bytearray(data)
    out[0x84:0xA4] = hashlib.sha256(data[img_start:img_start + img_len]).digest()
    struct.pack_into("<I", out, 0xAC, zlib.crc32(bytes(out[:0xAC])))
    print(f"filled image sha256 (img 0x{img_start:x}+0x{img_len:x})")
    return bytes(out)


def main():
    port = sys.argv[1]
    s = open_port(port)
    handshake(s)
    print("handshake OK")
    print("mac:", cmd(s, 0x42, want_data=True).hex())
    print("jedec:", cmd(s, 0x36, want_data=True).hex())
    if "--erase" in sys.argv:
        i = sys.argv.index("--erase")
        start, end = int(sys.argv[i + 1], 0), int(sys.argv[i + 2], 0)
        if start < 0xE000 and "--allow-boot2" not in sys.argv:
            raise SystemExit("refusing to erase boot2 (0x0-0xDFFF) through boot2; use the usbtest updater + --allow-boot2")
        cmd(s, 0x30, struct.pack("<II", start, end), timeout=30)
        print(f"erased 0x{start:x}-0x{end:x}")
    if "--write" in sys.argv:
        i = sys.argv.index("--write")
        addr = int(sys.argv[i + 1], 0)
        if addr < 0xE000 and "--allow-boot2" not in sys.argv:
            raise SystemExit("refusing to write boot2 (0x0-0xDFFF) through boot2 (it runs XIP from there); "
                             "use the usbtest updater app + --allow-boot2")
        data = fill_image_hash(open(sys.argv[i + 2], "rb").read())
        end = addr + len(data) - 1
        t0 = time.time()
        cmd(s, 0x30, struct.pack("<II", addr, end), timeout=30)
        print(f"erased 0x{addr:x}-0x{end:x} in {time.time() - t0:.2f}s")
        t0 = time.time()
        chunk = int(dict(a.split("=") for a in sys.argv if a.startswith("chunk=")).get("chunk", 2048))
        lost = 0
        for off in range(0, len(data), chunk):
            payload = struct.pack("<I", addr + off) + data[off:off + chunk]
            try:
                cmd(s, 0x31, payload, timeout=1.0)
            except RuntimeError as e:
                if "retry" not in sys.argv:
                    raise
                lost += 1
                print(f"  lost reply at 0x{addr + off:x} ({e}); resending")
                cmd(s, 0x31, payload, timeout=2.0)
        if lost:
            print(f"lost replies: {lost}")
        print(f"wrote {len(data)} B in {time.time() - t0:.2f}s")
        if "readverify" in sys.argv:  # read back with cmd 0x32 (usbtest updater has no SHA engine)
            back = bytearray()
            while len(back) < len(data):
                n = min(4096, len(data) - len(back))
                back += cmd(s, 0x32, struct.pack("<II", addr + len(back), n), want_data=True)
            ok = bytes(back) == data
            print("readback", "MATCH" if ok else "MISMATCH")
        else:
            sha = cmd(s, 0x3E, struct.pack("<II", addr, len(data)), want_data=True, timeout=30)
            ok = sha == hashlib.sha256(data).digest()
            print("sha256 readback", "MATCH" if ok else f"MISMATCH {sha.hex()}")
        if not ok:
            raise SystemExit(1)
    if "--por" in sys.argv:  # usbtest updater: plain power-on reset (0x22)
        try:
            cmd(s, 0x22)
        except Exception as e:  # noqa: BLE001
            print("por sent:", e)
        else:
            print("por acked")
    if "--reset" in sys.argv:
        try:
            cmd(s, 0x21)
        except Exception as e:  # noqa: BLE001 - device resets before/after acking
            print("reset sent:", e)
        else:
            print("reset acked")
    s.close()


if __name__ == "__main__":
    main()
