"""Run the real transfer loop against a byte-addressed NOR and scripted radio."""
import argparse
import ctypes as C
import hashlib
from pathlib import Path
import struct
import subprocess
import tempfile
import zlib

BASE, END, SECTOR = 0x10000, 0x68000, 4096
HERE = Path(__file__).resolve().parent
SHA = lambda b: hashlib.sha256(b).digest()
PREFIX = struct.pack('<BBI', 3, 2, 123)
RECEIVING, VERIFY_OK, VERIFY_FAIL, COMPLETE = 2, 3, 4, 6
ERROR, FLASH_ERROR, SIZE_ERROR, TIMEOUT = 0x10, 0x12, 0x13, 0x15

# Cut power in C, after the Python bus operation has returned. The worker
# never resumes from a cut or reset. Neither branch runs cleanup writes.
BRIDGE = r'''
#include "zc_ram_image.h"
#include <setjmp.h>
static jmp_buf env;
static int (*bus)(int,uint32_t,void *,uint32_t);
static int (*turn)(const uint8_t *,uint8_t *);
static uint32_t now;
extern void worker_main(const struct zc_ram_args *);
uint32_t worker_us(void) { return now; }
void worker_reset(void) { longjmp(env, 1); }
int radio_init(const struct zc_ram_args *a) { return 0; }
int flash_init(const struct zc_ram_args *a) { return 0; }
int radio_turn(const uint8_t *s, uint8_t *p) { now+=8000; return turn(s,p); }
static int op(int t,uint32_t a,void *p,uint32_t n) {
    int r=bus(t,a,p,n); if(r == -2) longjmp(env, 2); return r;
}
int erase(uint32_t a,uint32_t end) { return op(0,a,0,end-a+1); }
int write_page(uint32_t a,const uint8_t *p,uint32_t n) { return op(1,a,(void*)p,n); }
int read_sf(uint32_t a,uint8_t *p,uint32_t n) { return op(2,a,p,n); }
int run(const struct zc_ram_args *a, int (*b)(int,uint32_t,void*,uint32_t),
        int (*t)(const uint8_t*,uint8_t*)) {
    bus=b; turn=t; now=0; int r=setjmp(env); if(!r) worker_main(a); return r;
}
'''
BUS = C.CFUNCTYPE(C.c_int, C.c_int, C.c_uint32, C.c_void_p, C.c_uint32)
TURN = C.CFUNCTYPE(C.c_int, C.c_void_p, C.c_void_p)


def image(n):
    body = (bytes(range(251)) * ((n+250)//251))[:n-SECTOR]
    h = bytearray(SECTOR)
    h[:4] = b'BFNP'
    struct.pack_into('<4I', h, 0x74, 0x310, len(body), 0x23000000, SECTOR)
    h[0x84:0xa4] = SHA(body)
    struct.pack_into('<I', h, 0xac, zlib.crc32(h[:0xac]))
    return bytes(h)+body


def test(lib, img, *, cut=None, fault=None, noise=False, reason=COMPLETE, stop=None, wrong_sum=False):
    mem = bytearray(b'\xa5') * 0x80000
    mem[BASE:BASE+4] = b'BFNP'
    old = bytes(mem)
    ops, statuses, errors, noisy = [], [], [], set()
    seen_magic = False

    def bus(t, addr, p, n):
        nonlocal seen_magic
        if not (BASE <= addr < END and 0 < n <= END-addr):
            raise AssertionError(('outside slot',t,addr,n))
        if t == 2:
            C.memmove(p, bytes(mem[addr:addr+n]), n)
            if fault == 'commit-read' and seen_magic: return -1
            return 0
        if not ops and (t,addr,n) != (0,BASE,SECTOR): raise AssertionError('first mutation')
        if addr >= BASE+SECTOR and mem[BASE:BASE+4] == b'BFNP': raise AssertionError('old header still valid')
        if t == 0:
            assert n == SECTOR and not addr % SECTOR
        else:
            assert n <= 256-addr%256
        ops.append((t,addr,n))
        limit = n
        if cut and cut[0] == len(ops): limit = (0,n//2,n)[cut[1]]
        if t == 0: mem[addr:addr+limit] = b'\xff'*limit
        else:
            b = C.string_at(p, limit)
            for i, v in enumerate(b): mem[addr+i] &= v
        if fault == 'readback' and addr == BASE+SECTOR and t == 1:
            mem[addr+1] = 0  # program reported success but readback differs
        if fault == 'header-disturb' and addr == BASE+SECTOR-256 and t == 1:
            mem[BASE+4] ^= 1  # earlier header page changed before magic
        if t == 1 and addr == BASE: seen_magic = True
        if cut and cut[0] == len(ops): return -2
        if fault == 'program' and addr == BASE+SECTOR and t == 1: return -1
        return 0

    def turn(s, p):
        st = C.string_at(s,11)
        assert st[:7] == b'\xb2'+PREFIX
        state, seq, why = struct.unpack_from('<BHB',st,7)
        statuses.append((state,seq,why))
        if state not in (RECEIVING, VERIFY_OK): return 0
        def chunk(seq, ident=3, short=False, extra=b''):
            data = img[seq*60:seq*60+60-short]
            frame = bytes([0xb1,ident])+struct.pack('<H',seq)+data
            return frame + struct.pack('<I',zlib.crc32(frame)) + extra
        activate = b'\xb3'+PREFIX
        if stop and (seq >= stop[0] or state == VERIFY_OK):
            frame = {'silent': b'', 'abort': b'\xb4'+PREFIX+b'\0', 'duplicate':chunk(max(0,seq-1))}[stop[1]]
        elif state == VERIFY_OK: frame = activate
        elif noise and seq in (1,68,69) and (seq,8) not in noisy:
            k = next(i for i in range(9) if (seq,i) not in noisy)
            noisy.add((seq,k)); f = chunk(seq)
            if k: assert statuses[-2][1] == seq  # rejected frame did not advance
            frame = (chunk(seq-1),chunk(seq+1),f[:-1],f[:-1]+bytes([f[-1]^1]),chunk(seq,4),
                     chunk(seq,short=True),activate,b'\xb4'+PREFIX[:2]+bytes(4)+b'\0',chunk(seq,extra=b'x'))[k]
        else: frame = chunk(seq)
        C.memmove(p, frame, len(frame)); return len(frame)

    # Python exceptions cannot propagate through ctypes callbacks.
    def protect(fn):
        def wrapped(*args):
            try: return fn(*args)
            except Exception as e: errors.append(e); return -2
        return wrapped
    crc = zlib.crc32(img) ^ (1 if wrong_sum else 0)
    args = struct.pack('<III28xBB5xB128x',123,len(img),crc,3,1,84)
    r = lib.run(args, BUS(protect(bus)), TURN(protect(turn)))
    if errors: raise errors[0]
    assert mem[:BASE] == old[:BASE] and mem[END:] == old[END:]
    if cut:
        assert r == 2
        if mem[BASE:BASE+4] == b'BFNP': assert mem == old or mem[BASE:BASE+len(img)] == img
    else:
        assert r == 1 and len(statuses) >= 3 and all(s[0]==reason for s in statuses[-3:]), statuses[-3:]
        if reason != COMPLETE:
            assert mem == old or mem[BASE:BASE+4] != b'BFNP'
        else:
            assert mem[BASE:BASE+len(img)] == img and ops[-1] == (1,BASE,4)
            assert [a for t,a,_ in ops if t==0] == list(range(BASE,BASE+len(img),SECTOR))
    if noise: assert len(noisy) == 27
    return ops


def main():
    arg = argparse.ArgumentParser()
    arg.add_argument('--tinycrypt',type=Path,required=True); arg.add_argument('--app',type=Path)
    opt = arg.parse_args(); tc = opt.tinycrypt
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp); (tmp/'bridge.c').write_text(BRIDGE)
        dll = tmp/'nor.so'
        subprocess.run(['cc','-shared','-fPIC','-O2','-DZC_IN_RAM_WORKER','-DRAM_MODEL',
                        '-I'+str(HERE.parent/'platform/include'),'-I'+str(tc/'include'),
                        HERE/'update.c',HERE/'tracker.c',HERE/'flash.c',tc/'source/sha256.c',tc/'source/utils.c',
                        tmp/'bridge.c','-o',dll],check=True)
        lib = C.CDLL(str(dll)); lib.run.argtypes = [C.c_void_p,BUS,TURN]
        img = image(2*SECTOR+77)
        ops = test(lib,img,noise=True)
        for i in range(len(ops)):
            for j in range(3): test(lib,img,cut=(i+1,j))
        test(lib,img,stop=(2,'abort'),reason=ERROR)
        test(lib,img,stop=(1000,'abort'),reason=ERROR)  # abort while waiting for ACTIVATE
        test(lib,img,stop=(70,'duplicate'),reason=TIMEOUT)
        test(lib,img,stop=(70,'silent'),reason=TIMEOUT)
        test(lib,img,stop=(1000,'silent'),reason=TIMEOUT)  # VERIFY_OK, no ACTIVATE
        test(lib,img,wrong_sum=True,reason=VERIFY_FAIL)
        bad = bytearray(img); bad[SECTOR+11] ^= 1
        test(lib,bytes(bad),wrong_sum=None,reason=VERIFY_FAIL)  # host CRC matches, boot SHA does not
        test(lib,img,fault='program',reason=FLASH_ERROR)
        test(lib,img,fault='readback',reason=FLASH_ERROR)
        assert (1,BASE,4) not in test(lib,img,fault='header-disturb',reason=FLASH_ERROR)
        test(lib,img,fault='commit-read',reason=FLASH_ERROR)
        assert not test(lib,img[:-1],reason=SIZE_ERROR)
        assert not test(lib,img[:SECTOR],reason=SIZE_ERROR)
        assert not test(lib,image(END-BASE+1),reason=SIZE_ERROR)
        test(lib,image(END-BASE))
        if opt.app: test(lib,opt.app.read_bytes())
        # Rejected before dispatching to the NOR backend, including overflow.
        for addr in (BASE-1, BASE+1, END, 0xfffff000): assert lib.flash_erase_sector(addr) != 0
        for addr,n in ((END,1),(END-1,2),(BASE-1,1),(BASE+255,2),(BASE,0),(BASE,-1)):
            assert lib.flash_page(addr,None,n) != 0
        print(f'passed: {len(ops)*3} interrupted mutations, transfer errors, slot bounds and maximum image')

if __name__ == '__main__': main()
