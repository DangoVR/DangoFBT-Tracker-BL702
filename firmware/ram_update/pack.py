"""Pack an OTAW engine region (provisioned once at 0x68000; the build also writes region_ROLE.uf2 for boot2's
UF2 drive).

usage: pack.py OUT ROLE   (OUT/worker_ROLE.{bin,map} -> OUT/region_ROLE.bin, ROLE tracker or receiver)
"""
from pathlib import Path
import hashlib
import re
import struct
import sys

ROLES = {'tracker': 0, 'receiver': 1}  # header byte 52, zc_ram_image.h ZC_RAM_ROLE_*


def region(out, role):
    linkmap = (out / f'worker_{role}.map').read_text()
    def symbol(name):
        return int(re.search(r'^\s*(0x[\da-f]+)\s+' + name + r'\b', linkmap, re.M)[1], 16)
    image = (out / f'worker_{role}.bin').read_bytes()
    load, entry = 0x42014000, symbol('worker_entry')
    if not (0 < len(image) <= 65536 - 64 and len(image) == symbol('__flat_end') - load
            and 0 <= entry - 0x22014000 < len(image) and not entry % 2):
        raise ValueError('worker map does not match copy range')
    header = struct.pack('<4s4I32sB11x', b'OTAW', 2, len(image), load, entry,
                         hashlib.sha256(image).digest(), ROLES[role])
    (out / f'region_{role}.bin').write_bytes(header + image)


if __name__ == '__main__':
    if len(sys.argv) != 3 or sys.argv[2] not in ROLES:
        sys.exit(__doc__)
    region(Path(sys.argv[1]), sys.argv[2])
