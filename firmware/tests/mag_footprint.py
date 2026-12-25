"""Report BL702S magnetic calibration/driver code and history in linked builds.

Run with paths to one or more dangofbt_tracker_bl702.elf files. Requires the
RISC-V binutils on PATH and line info in the original ELF. LTO inlines parts
of these files into the sensor and calibration threads, so summing function
names loses a substantial fraction of the code.
"""
from collections import Counter
from pathlib import Path
import re
import subprocess
import sys
import zlib


def group(path):
    directory, _, name = path.rpartition('/')
    if directory == 'mag':
        return 'MMC5603 + frame handling'
    if directory == 'magneto' or (directory == 'calibration' and name.startswith(('ellipsoid.', 'mag_fit.'))):
        return 'Shared solver + robust fitting'
    if directory == 'calibration' and name.startswith(('cal_mag.', 'mag_common.', 'mag_point.', 'magneto.', 'online_mag.')):
        return 'Capture, validation and lifecycle'


def measure(elf):
    def run(tool, *args):
        return subprocess.check_output(['riscv64-unknown-elf-' + tool, *args, elf], text=True)

    symbols = run('nm', '-S')
    image = elf.with_suffix('.bin').read_bytes()
    pool = int(re.search(r'^\w+ (\w+) [bB] pool(?:\.\S+)?$', symbols, re.M)[1], 16)
    limit = int(re.search(r'^(\w+) \w __fsymtab_start$', symbols, re.M)[1], 16)
    ram = int(re.search(r'^(\w+) \S __HeapBase$', symbols, re.M)[1], 16) - 0x42014000
    counts = Counter()
    current = None
    for line in run('objdump', '-dl').splitlines():
        if line.startswith('/') or line.startswith('??:'):
            current = group(line.split(':')[0].partition('/sensor/')[2])
        elif re.match(r'^[0-9a-f]+ <.+>:', line):
            current = None
        elif current:
            match = re.match(r'^([0-9a-f]+):\s+([0-9a-f]+)\s', line)
            if match and int(match[1], 16) < limit:
                counts[current] += len(match[2]) // 2
    if len(counts) != 3:
        raise ValueError(f'{elf} needs linked BL702S code with source lines')
    print(f'{elf}  CRC32 {zlib.crc32(image):08X}')
    for name, size in sorted(counts.items()):
        print(f'  {name:<38} {size:7,} B')
    print(f'  Dedicated instructions {sum(counts.values()):,} B, pool {pool:,} B')
    print(f'  Whole image {len(image):,} B, main static RAM {ram:,} B')


if __name__ == '__main__':
    if len(sys.argv) < 2:
        raise SystemExit('usage: mag_footprint.py TRACKER.elf [TRACKER.elf ...]')
    for item in sys.argv[1:]:
        measure(Path(item))
