"""Make a BL702 .bin canonical and write its .uf2 (boot2 UF2 drive, esb_ota.py).

usage: uf2.py [--boot2 | --region] IMAGE.bin   (writes IMAGE.uf2 next to IMAGE.bin)

  (default)  tracker or receiver app at 0x10000 (at most 0x58000 bytes)
  --boot2    boot2 at 0x0 (at most 0xE000 bytes)
  --region   RAM OTA engine region ("OTAW") at 0x68000 (at most 0x10000 bytes)

Canonical (app, boot2; IMAGE.bin is rewritten in place): the boot header carries the body SHA-256
instead of the SDK's 0xdeadbeef placeholder, and its CRC is recomputed. boot2 and the ROM accept
either for an app; boot2's UF2 self-update and the RAM updater need the real hash. UF2: 512-byte
blocks with 256-byte payloads at the image's flash addresses (esb_ota.py keeps blocks at or above
its 0x1000 default offset). The last block carries only the remaining bytes, so the parsed image
and CRC32 equal the .bin exactly. Family 0x11de784a is Microsoft's registered "M0SENSE BL702"
(uf2families.json), the only family boot2 accepts; esb_ota.py ignores it.
"""
import hashlib
from pathlib import Path
import struct
import sys
import zlib

FAMILY = 0x11DE784A
KINDS = {  # base, maximum size, boot header body offset (None: no boot header)
    'app': (0x10000, 0x58000, 0x1000),
    'boot2': (0x0, 0xE000, 0x2000),
    'region': (0x68000, 0x10000, None),
}


def canonical(data, slot, body):
    if not body < len(data) <= slot or data[:4] != b'BFNP':
        raise ValueError(f'expected a BFNP image of at most 0x{slot:x} bytes')
    length, entry, offset = struct.unpack_from('<III', data, 0x78)
    if offset != body or offset + length != len(data) or entry != 0x23000000:
        raise ValueError('bad XIP entry, body offset or image length')
    if data[0xAC:0xB0] not in (b'\xef\xbe\xad\xde', struct.pack('<I', zlib.crc32(data[:0xAC]))):
        raise ValueError('bad boot header CRC')
    digest = hashlib.sha256(data[offset:]).digest()
    if data[0x84:0xA4] not in (digest, b'\xef\xbe\xad\xde' + bytes(28)):
        raise ValueError('bad boot header body SHA-256')
    out = bytearray(data)
    out[0x84:0xA4] = digest
    struct.pack_into('<I', out, 0xAC, zlib.crc32(out[:0xAC]))
    return bytes(out)


def uf2(image, base):
    count = (len(image) + 255) // 256
    blocks = []
    for i in range(count):
        chunk = image[i * 256:(i + 1) * 256]
        head = struct.pack('<8I', 0x0A324655, 0x9E5D5157, 0x2000, base + i * 256, len(chunk), i, count, FAMILY)
        blocks.append(head + chunk.ljust(476, b'\0') + struct.pack('<I', 0x0AB16F30))
    return b''.join(blocks)


def main(path, kind='app'):
    base, slot, body = KINDS[kind]
    path = Path(path)
    image = path.read_bytes()
    if body is None:
        if not 64 < len(image) <= slot or image[:4] != b'OTAW':
            raise ValueError(f'expected an OTAW region of at most 0x{slot:x} bytes')
    else:
        image = canonical(image, slot, body)
        path.write_bytes(image)
    path.with_suffix('.uf2').write_bytes(uf2(image, base))
    print(f'{path.with_suffix(".uf2").name}: base 0x{base:x}, {len(image)} bytes, CRC32 0x{zlib.crc32(image):08x}')


if __name__ == '__main__':
    args = sys.argv[1:]
    kind = 'app'
    if args and args[0] in ('--boot2', '--region'):
        kind = args.pop(0)[2:]
    if len(args) != 1:
        sys.exit(__doc__)
    try:
        main(args[0], kind)
    except (OSError, ValueError) as err:
        sys.exit(f'uf2.py: {err}')
