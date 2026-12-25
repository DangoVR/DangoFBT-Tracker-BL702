"""Check the final (relocations retained) RV32 worker before making a flat binary.

usage: check_link.py CROSS ELF [tracker|receiver]
"""
import bisect
import collections
from pathlib import Path
import re
import struct
import subprocess
import sys

cross, elf, *rest = sys.argv[1:]
role = rest[0] if rest else 'tracker'
assert role in ('tracker', 'receiver'), role

def tool(cmd, *args):
    return subprocess.check_output([cross + cmd, *args, elf], text=True)

def require(cond, message):
    if not cond:
        sys.exit('RAM worker: ' + message)

base, execbase, scratch, bss, transition = 0x42014000, 0x22014000, 0x42024000, 0x42024400, 0x4202f000
sections = {}
for m in re.finditer(r'^\s*\d+ (\S+)\s+(\w+)\s+(\w+)\s+(\w+)\s+(\w+)\s+2\*\*\d+\n([^\n]+)',
                     tool('objdump', '-h'), re.M):
    name, size, vma, lma, off, flags = m.groups()
    if 'ALLOC' in flags:
        sections[name] = tuple(int(x, 16) for x in (size, vma, lma, off))
require(set(sections) == {'.text', '.data', '.bss', '.stack'}, 'unexpected alloc sections ' + str(sections))
ts, ta, tl, _ = sections['.text']
ds, da, dl, do = sections['.data']
bs, ba, _, _ = sections['.bss']
ss, sa, _, _ = sections['.stack']
require(ta == execbase and tl == base and tl+ts == da == dl and da+ds <= scratch-64,
        'bad load aliases or binary too long')
require(ba == bss and sa >= ba+bs and sa+ss <= transition, 'scratch/BSS/stack overlap')
require(not tool('nm', '-u').strip(), 'undefined symbols')
symbols = {}
functions = {}
for line in tool('nm', '-nS').splitlines():
    fields = line.split()
    if len(fields) not in (3, 4): continue
    addr = int(fields[0], 16)
    symbols[fields[-1]] = addr
    if len(fields) == 4 and fields[-2] in ('T', 't', 'W') and ta <= addr < ta+ts:
        functions[addr] = fields[-1]
required = 'worker_entry worker_vectors worker_trap worker_irq worker_main worker_reset update_commit'.split()
required += {'tracker': 'lmac154_init LMAC154_ISR lmac154_rxDoneEvent lmac154_txDoneEvent rf702_rf_init '
                        'rf702_full_calibration radio_turn',
             'receiver': 'usb_poll usbhw_events'}[role].split()
for name in required:
    require(ta <= symbols.get(name, 0) < ta+ts, 'missing RAM symbol ' + name)
require(symbols['worker_entry'] == execbase and not symbols['worker_trap'] % 256
        and not symbols['worker_vectors'] % 64, 'bad entry/vector alignment')
require(symbols['__sp'] == sa+ss and symbols['__flat_end'] == da+ds, 'extent mismatch')

# Every resolved symbolic reference, including libgcc jump-table words, has
# to stay in its actual section. MMIO and the ROM ABI are immediates below.
vec = symbols['worker_vectors']
vec_count = 0
table_words = set()
for line in tool('readelf', '-rW').splitlines():
    if 'R_RISCV_' not in line: continue
    off, _, typ, *tail = line.split()
    if typ in ('R_RISCV_NONE', 'R_RISCV_RELAX'): continue
    ref = int(tail[0], 16) + int(tail[-1], 16) * (-1 if tail[-2] == '-' else 1)
    site = int(off, 16)
    text = ta <= ref < ta+ts
    require(text or da <= ref < da+ds or ba <= ref <= sa+ss, 'external relocation: ' + line)
    if typ in ('R_RISCV_BRANCH', 'R_RISCV_JAL', 'R_RISCV_RVC_BRANCH', 'R_RISCV_RVC_JUMP'):
        require(text and not ref % 2, 'external branch: ' + line)
    if vec <= site < vec+320:
        require(typ == 'R_RISCV_32' and ref == symbols['worker_irq'], 'bad vector: ' + line)
        vec_count += 1
    if da <= site < da+ds and typ == 'R_RISCV_32' and text:
        table_words.add(site)
require(vec_count == 80, 'incomplete vector table')

def forbidden(x):
    # All four SF remaps, plus the pre-XIP boot header window.
    return ((0x20000000 <= x < 0x60000000 and 0x02fff000 <= (x & 0x0fffffff) < 0x04000000)
            or 0x40010000 <= x < 0x40010800)

blob = Path(elf).read_bytes()
for i in range(do, do+ds-3, 4):
    value, = struct.unpack_from('<I', blob, i)
    addr = da + i - do
    # SHA round 35 is the scalar 0x53380d13, not a pointer through SF remap 2.
    scalar = addr == symbols['k256'] + 35*4 and value == 0x53380d13
    require(not forbidden(value) or scalar, f'flash or HBN data literal {value:#x} at {addr:#x}')

# Indirect transfers: two IRQ callbacks registered by the linked RF objects,
# five BL702 ROM table entries, and the bounded __divdf3 switch in libgcc.
rom = {'flash_init': 0x21018930, 'worker_reset': 0x21018890, 'flash_erase_sector': 0x21018998,
       'flash_page': 0x2101899c, 'flash_readback': 0x210189d8}
starts = sorted(functions)
frame = collections.defaultdict(int)
calls = collections.defaultdict(set)
dis = tool('objdump', '-d').splitlines()
for i, line in enumerate(dis):
    m = re.match(r'^([0-9a-f]+):\s+([0-9a-f]+)\s+(\S+)\s*(.*)', line)
    if not m: continue
    pc, bits, op, args = m.groups(); pc = int(pc, 16)
    if vec <= pc < vec+320: continue
    require(not (len(bits) == 8 and int(bits, 16) & 127 == 0x2f), 'atomic opcode: '+line)
    func = functions[starts[bisect.bisect_right(starts, pc)-1]] if pc >= starts[0] else 'worker_entry'
    if op == 'lui':
        value = int(args.split(',')[1].split()[0], 16) << 12
        # Only flash-address value: comparison against the BFNP entry field.
        compare = (func in ('worker_main', 'update_consume') and value == 0x23000000 and '\tbne\t' in dis[i+1])
        if forbidden(value) and not compare:
            # 0x40010000 rounded high part of the AON register 0x4000f884.
            require(value == 0x40010000 and func == 'lmac154_resetTx' and
                    '4000f884' in '\n'.join(dis[i:i+12]), 'external address literal: '+line)
    if op in ('jalr', 'jr'):
        prev = '\n'.join(dis[max(0,i-12):i])
        if func in rom: require(hex(rom[func])[2:] in prev, 'unexpected ROM table index: '+line)
        elif func == 'worker_irq' and role == 'tracker':
            require('<calibration>' in prev or '<mac_irq>' in prev, 'unknown IRQ callback')
        elif func == '__divdf3' and role == 'tracker':
            m = re.search(r'# ([a-f\d]+) <\.L\d+>', prev)
            require(m and all(int(m[1],16)+4*j in table_words for j in range(15)), 'unresolved switch table')
        else: sys.exit('RAM worker: unexpected indirect jump in '+func+': '+line)
    if op == 'addi' and args.startswith('sp,sp,-'):
        frame[func] += int(args.split('-')[1].split()[0])
    if op in ('jal', 'j'):
        dst = re.match(r'([\da-f]+) <', args)
        if dst and int(dst[1], 16) in functions:
            callee = functions[int(dst[1],16)]
            if func != callee: calls[func].add(callee)

# Static high bound for each IRQ path (tail calls counted as calls). No
# FreeRTOS context frame: worker_irq saves registers on the worker stack.
def walk(f, path=()):
    require(f not in path, 'recursive path through '+f)
    child = max((walk(c, path+(f,)) for c in calls[f]), default=(0, ()))
    return (frame[f]+child[0], (f,)+child[1])
# Tracker: the two IRQ callbacks. Receiver: interrupts stay off; a trap goes to worker_reset.
irq_roots = {'tracker': ('rf702_full_calibration', 'LMAC154_ISR'), 'receiver': ('worker_reset',)}[role]
for root in irq_roots + ('worker_main',):
    size, chain = walk(root)
    print(f'{root}: {size} B direct chain: '+ ' -> '.join(chain))
irq = frame['worker_irq'] + max(walk(r)[0] for r in irq_roots)
# ROM calls use their own leaf frames on the same stack (allow 1 KiB).
require(walk('worker_main')[0] + irq + 1024 <= ss, 'insufficient stack')
print(f'{role}: loaded {ts+ds} B, BSS {bs} B, stack {ss} B, IRQ bound {irq} B')
