#!/usr/bin/env python3
"""Run esb_ota.py against the BL702 OTA path.

    uv run --no-project python -I firmware/tests/ota_tool_test.py TRACKER.bin [path/to/esb_ota.py]

TRACKER.uf2 must sit next to TRACKER.bin (the build writes both). Checks:
  1. esb_ota.py's own UF2 parser yields base 0x10000 and exactly the .bin (size, CRC32).
  2. --list, --info, an update with -t/-b, a board mismatch and a two-tracker batch,
     with only the USB and radio links simulated:
       esb_ota.py -> fake hidapi -> receiver hid.c + esb_ota.c (native)
       -> PING/pull exchanges -> tracker esb_ota.c + RAM worker update.c/flash.c (native)
     The worker writes a byte array standing in for the NOR flash.
"""
import builtins
import contextlib
import ctypes as C
import io
import os
from pathlib import Path
import random
import runpy
import subprocess
import sys
import tempfile
import threading
import time
import types
import zlib

ROOT = Path(__file__).resolve().parents[2]
PORT = ROOT / 'firmware'
RX = PORT / 'fork/receiver/src'
TC = Path(os.environ.get('BL_SDK_BASE', ROOT / 'bouffalo_sdk')) / 'components/wireless/bluetooth/blestack/src/common/tinycrypt'
ID, PIPE, SERIAL = 3, 1 + 3 % 7, '000000000001'

KERNEL = r'''
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#define k_malloc malloc
#define k_free free
#include <stddef.h>
#include <string.h>
#include <errno.h>
#define MIN(a,b) ((a)<(b)?(a):(b))
#define printk(...) ((void)0)
#define irq_lock() 0
#define irq_unlock(k) ((void)(k))
extern uint32_t now;
static inline uint32_t k_uptime_get_32(void) {return now;}
static inline int64_t k_uptime_get(void) {return now;}
#define BUILD_ASSERT _Static_assert
#define __packed __attribute__((packed))
#define __aligned(n) __attribute__((aligned(n)))
#define __noinit
#define ARG_UNUSED(x) (void)(x)
#define SYS_INIT(...)
#define K_THREAD_DEFINE(...)
#define LOG_MODULE_REGISTER(...)
#define LOG_ERR(...)
#define LOG_WRN(...)
#define LOG_INF(...)
#define K_NO_WAIT 0
struct k_work {int unused;}; struct k_work_delayable {int unused;}; struct k_timer {int unused;};
#define K_WORK_DEFINE(n,fn) struct k_work n
#define K_TIMER_DEFINE(n,...) struct k_timer n
#define k_work_init_delayable(...)
#define k_work_schedule(...)
#define k_work_reschedule(...)
#define k_work_submit(...)
#define k_timer_start(...)
#define k_msleep(...)
struct k_msgq {int size, full; uint8_t data[96];};
#define STRUCT_SECTION_ITERABLE(t,n) struct t n
#define Z_MSGQ_INITIALIZER(q,b,s,n) {.size=(s)}
static int k_msgq_put(struct k_msgq *q, const void *p, int t) {
 if (q->full) return -1; q->full=1; memcpy(q->data,p,q->size); return 0;
}
static int k_msgq_get(struct k_msgq *q, void *p, int t) {
 if (!q->full) return -1; q->full=0; memcpy(p,q->data,q->size); return 0;
}
typedef int atomic_val_t, atomic_t;
#define ATOMIC_INIT(n) n
#define ATOMIC_DEFINE(n,b) int n
#define atomic_get(p) (*(p))
static int atomic_set(int *p,int v) {int old=*p; *p=v; return old;}
#define atomic_add(p,n) (*(p)+=(n))
static bool atomic_cas(int *p,int a,int b) {if(*p!=a)return false;*p=b;return true;}
#define atomic_test_and_set_bit(n,b) atomic_set(&(n),1)
#define atomic_test_and_clear_bit(n,b) atomic_set(&(n),0)
#define atomic_clear_bit(n,b) ((n)=0)
'''

RECEIVER = r'''
#include "hid.c"
#include <esb.h>
#include <zlib.h>
uint32_t now;
uint8_t stored_trackers = 16;
uint64_t stored_tracker_addr[MAX_TRACKERS];
bool ready3 = true;
bool zc_ota_ready(uint8_t id) {return id == 3 && ready3;}
void receiver_ota_process_hid(const uint8_t *p, size_t n) {} /* receiver self-OTA: receiver_ota_test.py */
uint32_t crc32_ieee(const uint8_t *p, size_t n) {return crc32(0,p,n);}
uint32_t crc32_ieee_update(uint32_t c, const uint8_t *p, size_t n) {return crc32(c,p,n);}
static uint8_t usb_in[64]; static uint16_t in_len;
int hid_device_register(const struct device *d, const uint8_t *p, const uint16_t n,
                        const struct hid_device_ops *ops) {return 0;}
int hid_device_submit_report(const struct device *d, const uint16_t n, const uint8_t *p) {
 if(n!=64)return -1; memcpy(usb_in,p,n); in_len=n; return 0;
}
void init(void) {hid_fifo_init(); hid_ready=true; hid_ep_in_busy=0; in_len=0;}
void usb_out(const uint8_t *p, uint16_t n) { output_report_cb(hdev,n,p); hid_cmd_work_handler(NULL); }
int usb_read(uint8_t *out) {
 send_report(NULL); int n=in_len; memcpy(out,usb_in,n); in_len=0;
 if(n) input_report_done_cb(hdev,(uint8_t*)ep_report_buffer); return n;
}
void advance_to(uint32_t ms) {now=ms; hid_maintenance();}
int ack(uint8_t id,uint32_t pipe,const uint8_t *rx,uint8_t len,uint8_t *out) {
 struct esb_payload a; bool has=true; esb_ota_relay_fill_ack(id,pipe,&a,&has,rx,len);
 if(!has)return 0; if(a.pipe!=pipe || a.noack)return -1;
 memcpy(out,a.data,a.length); return a.length;
}
'''

TRACKER = r'''
#define OTA_BEGIN_TEST 1
#define OTA_RAM 1
#define CONFIG_BOARD_TARGET "bl702s"
#define FW_VERSION_MAJOR 1
#define FW_VERSION_MINOR 0
#define FW_VERSION_PATCH 0
#define BUILD_YEAR 2026
#define BUILD_MONTH 12
#define BUILD_DAY 1
#define BUILD_HOUR 12
#define BUILD_MIN 34
#define BUILD_SEC 56
#include <setjmp.h>
#include <errno.h>
#include <string.h>
#include "esb_ota_flash.h"
typedef int atomic_t;
#define atomic_get(a) (*(a))
#define atomic_set(a,b) (*(a) = (b))
#define atomic_clear(a) atomic_set(a,0)
#define ZW_CONN 3
static jmp_buf reboot;
static uint32_t (*clock_us)(void);
static int (*turn_cb)(const uint8_t *, uint8_t *);
static uint32_t size;
uint8_t nor[0x80000];
static uint8_t connection_get_id(void) {return 3;}
uint32_t ota_image_size(void) {return size;}
uint32_t ota_now(void) {return clock_us();}
bool ota_bus_idle(void) {return true;}
int ota_prepare(struct ota_worker *w, struct zc_ram_args *a, uint32_t deadline)
{ static const uint8_t code[2]; *w = (struct ota_worker){code, 2, ZC_RAM_EXEC}; a->cfg_len = 84; return 0; }
static int zc_wd_wait(int ch, uint32_t ms) {return 0;}
static int main_imu_ota_suspend(void) {return 0;}
static void main_imu_resume(void) {}
static int zc_radio_stop(uint32_t d, uint8_t *rf, uint8_t addr[5]) {*rf = 8; memcpy(addr, "12345", 5); return 0;}
static void zc_radio_resume(void) {}
static int zc_wd_takeover(void) {return 0;}
extern void worker_main(const struct zc_ram_args *);
void zc_enter_ram(const struct zc_ram_args *a, const uint8_t *s, uint32_t n, uint32_t e, uint32_t sz)
{ static struct zc_ram_args copy; copy = *a; worker_main(&copy); __builtin_unreachable(); }
#include "esb_ota.c"
uint32_t worker_us(void) {return clock_us();}
void worker_reset(void) {longjmp(reboot, 1);}
int radio_init(const struct zc_ram_args *a) {return 0;}
int flash_init(const struct zc_ram_args *a) {return 0;}
int radio_turn(const uint8_t *s, uint8_t *p) {return turn_cb(s, p);}
int erase(uint32_t a, uint32_t end) {memset(nor + a, 0xff, end - a + 1); return 0;}
int write_page(uint32_t a, const uint8_t *p, uint32_t n) {for (uint32_t i = 0; i < n; ++i) nor[a+i] &= p[i]; return 0;}
int read_sf(uint32_t a, uint8_t *p, uint32_t n) {memcpy(p, nor + a, n); return 0;}
void setup(uint32_t (*c)(void), int (*t)(const uint8_t *, uint8_t *), uint32_t n)
{ clock_us = c; turn_cb = t; size = n; memset(nor, 0xa5, sizeof(nor)); }
/* 1: the worker ran and reset the chip; the app restarts with fresh state. */
int service(void)
{
    if (setjmp(reboot)) {
        busy = 0; dirty = false; pending_sent = false; info_left = 0;
        memset(result, 0, sizeof(result));
        return 1;
    }
    esb_ota_service();
    return 0;
}
'''

CLOCK = C.CFUNCTYPE(C.c_uint32)
TURN = C.CFUNCTYPE(C.c_int, C.c_void_p, C.c_void_p)


def build(tmp):
    for name, text in {
        'zephyr/kernel.h': KERNEL,
        'globals.h': '#include <zephyr/kernel.h>\n#define MAX_TRACKERS 16\nextern uint8_t stored_trackers;\nextern uint64_t stored_tracker_addr[16];',
        'zephyr/device.h': 'struct device;\n#define DEVICE_DT_GET(...) NULL\n#define device_is_ready(...) 1',
        'connection/esb.h': '#define esb_get_stats_detailed_enabled() 0',
        'esb.h': '#pragma once\n#include <stdint.h>\nstruct esb_payload {uint8_t length, pipe, noack, data[72];};',
        'rcv_hid_cmd.h': '#define RCV_HID_TYPE_CMD_ACK 251\n#define RCV_HID_TYPE_CMD 254\n#define RCV_HID_TYPE_DEVICE_ADDR 255\n#define RCV_HID_CMD_LEN 16',
        'rcv_cmd.h': '#define rcv_cmd_process_hid(...) 0\n#define rcv_cmd_set_async_ack(...)',
        'tracker_events.h': '#define tracker_events_usb_generation() 1\n#define tracker_events_usb_reset()\n#define tracker_events_hid_valid(...) 1',
        'usb.h': '#define receiver_usb_is_enabled() 1\n#define receiver_usb_is_configured() 1\n#define receiver_usb_set_state_callback(...)',
        'receiver.c': RECEIVER, 'tracker.c': TRACKER,
    }.items():
        (tmp / name).parent.mkdir(parents=True, exist_ok=True)
        (tmp / name).write_text(text)
    (tmp / 'hid.c').write_bytes((RX / 'hid.c').read_bytes())
    inc = [tmp, RX, PORT / 'platform/include', PORT / 'zcompat/include']
    subprocess.run(['cc', '-std=gnu11', '-O2', '-shared', '-fPIC', *[f'-I{i}' for i in inc], tmp / 'receiver.c',
                    RX / 'esb_ota.c', '-lz', '-o', tmp / 'rx.so'], check=True)
    sysdir = PORT / 'fork/tracker/src/system'
    subprocess.run(['cc', '-std=gnu11', '-O2', '-shared', '-fPIC', '-DZC_IN_RAM_WORKER', '-DRAM_MODEL',
                    f'-I{sysdir}', f'-I{PORT / "platform/include"}', f'-I{TC / "include"}', tmp / 'tracker.c',
                    PORT / 'ram_update/update.c', PORT / 'ram_update/tracker.c', PORT / 'ram_update/flash.c', TC / 'source/sha256.c',
                    TC / 'source/utils.c', '-o', tmp / 'trk.so'], check=True)
    return C.CDLL(str(tmp / 'rx.so')), C.CDLL(str(tmp / 'trk.so'))


class Link:
    """Receiver and one tracker. Radio losses are random but seeded."""

    def __init__(self, rx, trk, image):
        self.rx, self.trk, self.lock = rx, trk, threading.Lock()
        self.t0, self.rng, self.reboots = time.monotonic(), random.Random(7), 0
        self.clock = CLOCK(lambda: int((time.monotonic() - self.t0) * 1e6) & 0xffffffff)
        self.turn = TURN(self._turn)
        self.errors = []
        trk.setup(self.clock, self.turn, len(image))
        rx.init()
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _ms(self):
        return int((time.monotonic() - self.t0) * 1000)

    def _ack(self, rx_frame):
        out = C.create_string_buffer(72)
        n = self.rx.ack(ID, PIPE, rx_frame, len(rx_frame or b''), out)
        assert n >= 0
        return out.raw[:n]

    def _turn(self, s, p):
        try:
            st = C.string_at(s, 11)
            pull = st[7] in (2, 3)
            with self.lock:
                self.rx.advance_to(self._ms())
                if self.rng.random() < 0.02:
                    return -1           # request lost
                body = self._ack(st) if pull else b''
                self.rx.esb_ota_relay_process_tracker_packet(st, 11)
            if not pull:
                return 0
            if self.rng.random() < 0.02:
                return -1               # reply lost
            if not body:
                time.sleep(0.0005)
            C.memmove(p, body, len(body))
            return len(body)
        except Exception as e:          # ctypes callbacks cannot raise
            self.errors.append(e)
            return -1

    def _run(self):
        buf = C.create_string_buffer(16)
        motion = bytes([1, ID]) + bytes(range(1, 15))
        while not self.stop.is_set():
            with self.lock:              # the PING; its reply may be an OTA control body
                self.rx.advance_to(self._ms())
                body = self._ack(None)
                if not self.rx.esb_ota_relay_is_active():
                    self.rx.hid_write_packet_n(motion, 0xC8)
            if body:
                self.trk.esb_ota_process_rx_packet(body, len(body))
            for _ in range(6):           # own TDMA slots
                n = self.trk.zc_ota_frame(buf)
                if not n:
                    break
                with self.lock:
                    self.rx.esb_ota_relay_process_tracker_packet(buf, n)
                self.trk.zc_ota_frame_sent(n)
            self.reboots += self.trk.service()
            time.sleep(0.005)

    def close(self):
        self.stop.set()
        self.thread.join()
        assert not self.errors, self.errors


def fake_hid(link):
    class Device:
        dropped_info = False
        def open_path(self, path): pass
        def open(self, vid, pid): pass
        def set_nonblocking(self, on): pass
        def close(self): pass
        def get_product_string(self): return 'DangoFBT-Receiver'

        def write(self, data):
            assert data[0] == 0 and len(data) == 65
            with link.lock:
                link.rx.usb_out(bytes(data[1:]), 64)
            return 65

        def read(self, n, timeout_ms=0):
            end = time.monotonic() + timeout_ms / 1000
            buf = C.create_string_buffer(64)
            while True:
                with link.lock:
                    k = link.rx.usb_read(buf)
                if k:
                    data = bytearray(buf.raw[:k])
                    # Drop the flash-base chunk once, as observed on a live tracker.
                    for offset in range(0, k, 16):
                        if not self.dropped_info and data[offset:offset+3] == bytes([0xf1, ID, 4]):
                            data[offset:offset+16] = bytes(16)
                            self.dropped_info = True
                    return list(data)
                if time.monotonic() >= end:
                    return []
                time.sleep(0.001)
    return types.SimpleNamespace(
        device=Device,
        enumerate=lambda vid=0, pid=0: [{'path': b'sim', 'serial_number': SERIAL, 'product_string': 'DangoFBT'}])


def tool(script, *argv):
    out = io.StringIO()
    sys.argv = [str(script), *map(str, argv)]
    old_input, builtins.input = builtins.input, lambda prompt='': 'y'
    code = 0
    try:
        with contextlib.redirect_stdout(out):
            runpy.run_path(str(script), run_name='__main__')
    except SystemExit as e:
        code = e.code or 0
    finally:
        builtins.input = old_input
    return code, out.getvalue()


def main():
    binfile = Path(sys.argv[1])
    script = Path(sys.argv[2] if len(sys.argv) > 2 else PORT.parent / 'tools/esb_ota.py')
    image = binfile.read_bytes()
    uf2 = binfile.with_suffix('.uf2')

    sys.modules['hid'] = types.SimpleNamespace()  # esb_ota.py imports hidapi at load
    lib = runpy.run_path(str(script), run_name='esb_ota_lib')
    with contextlib.redirect_stdout(io.StringIO()):
        fw = lib['parse_firmware'](uf2, 0x1000)
    assert fw.base_address == 0x10000, hex(fw.base_address)
    assert fw.data == image and fw.crc32 == zlib.crc32(image), 'UF2 payload differs from the .bin'
    print(f'uf2: base 0x{fw.base_address:x}, {len(fw.data)} bytes, CRC32 0x{fw.crc32:08x} == .bin')

    with tempfile.TemporaryDirectory() as tmp:
        rx, trk = build(Path(tmp))
        rx.esb_ota_relay_enable.restype = C.c_bool
        rx.esb_ota_relay_enable.argtypes = [C.c_bool]
        assert rx.esb_ota_relay_enable(True)
        assert rx.esb_ota_relay_enable(False)
        assert rx.esb_ota_relay_enable(True)
        link = Link(rx, trk, image)
        sys.modules['hid'] = fake_hid(link)
        nor = (C.c_uint8 * 0x80000).in_dll(trk, 'nor')
        try:
            code, out = tool(script, '--list')
            assert code == 0 and f'serial: {SERIAL}' in out and f'Tracker {ID}' in out and 'online' in out, out
            print('--list: receiver and tracker 3 online')

            code, out = tool(script, '--info', '-t', ID)
            for want in ('Firmware Version: 1.0.0', 'Build Date:      2026-12-01 12:34:56',
                         f'Firmware Size:   {len(image)} bytes', 'Bootloader:      none', 'OTA Protocol:    v1',
                         'Board Target:    bl702s', 'Flash Base:      0x00010000'):
                assert want in out, (want, out)
            print('--info: version, build date, size, bootloader none, protocol v1, bl702s, 0x10000')

            code, out = tool(script, uf2, '-t', ID, '-b', 'm0sense/bl702')
            assert code == 1 and f'Tracker {ID}: Rejected (BOARD_MISMATCH)' in out, out
            assert bytes(nor[0x10000:0x10100]) == b'\xa5' * 256 and link.reboots == 0
            print('wrong -b: Rejected (BOARD_MISMATCH), flash untouched')

            start = time.monotonic()
            code, out = tool(script, uf2, '-t', f'{ID},4', '-b', 'bl702s')
            took = time.monotonic() - start
            for want in ('Tracker 4: Rejected (ERROR)', f'Tracker {ID}: Ready', f'Tracker {ID}: CRC32 verified OK',
                         f'CRC32:        0x{zlib.crc32(image):08X}', 'OTA update completed successfully'):
                assert want in out, (want, out[-3000:])
            assert f'Tracker {ID}: Firmware activated' in out or f'Tracker {ID}: No response (may have rebooted' in out
            deadline = time.monotonic() + 5
            while link.reboots < 1 and time.monotonic() < deadline:
                time.sleep(0.05)
            assert link.reboots == 1
            assert bytes(nor[0x10000:0x10000 + len(image)]) == image
            assert bytes(nor[:0x10000]) == b'\xa5' * 0x10000 and bytes(nor[0x68000:]) == b'\xa5' * 0x18000
            print(f'update -t {ID},4 -b bl702s: tracker 4 refused (one at a time), tracker {ID} '
                  f'verified, activated, flash == image, 0x0-0xFFFF and 0x68000+ untouched ({took:.1f} s, 2% loss)')

            # Tracker 3 not linked yet at BEGIN (relinking after another tracker's session): the receiver holds
            # the BEGIN and starts the session once the link is back.
            ready = C.c_bool.in_dll(rx, 'ready3')
            ready.value = False
            threading.Timer(4.0, lambda: setattr(ready, 'value', True)).start()
            start = time.monotonic()
            code, out = tool(script, uf2, '-t', ID, '-b', 'bl702s')
            took = time.monotonic() - start
            assert code == 0 and f'Tracker {ID}: Ready' in out and f'Tracker {ID}: CRC32 verified OK' in out, out[-3000:]
            deadline = time.monotonic() + 5
            while link.reboots < 2 and time.monotonic() < deadline:
                time.sleep(0.05)
            assert link.reboots == 2 and bytes(nor[0x10000:0x10000 + len(image)]) == image
            print(f'BEGIN while tracker {ID} relinks (4 s): held, then verified and activated ({took:.1f} s)')

            # Never linked: the hold ends after 14 s with STATUS ERROR, before esb_ota.py's own 15 s.
            ready.value = False
            start = time.monotonic()
            code, out = tool(script, uf2, '-t', ID, '-b', 'bl702s')
            took = time.monotonic() - start
            assert code == 1 and f'Tracker {ID}: Rejected (ERROR)' in out, out[-3000:]
            assert 13.5 < took < 15.5, took
            ready.value = True
            time.sleep(0.5)
            assert not rx.esb_ota_relay_is_active() and link.reboots == 2
            print(f'tracker {ID} never relinks: Rejected (ERROR) after {took:.1f} s, no session afterwards')

            # ABORT drops a held BEGIN: no session once the link is back.
            ready.value = False
            begin = bytearray(64)
            begin[0], begin[1] = 0xf2, ID
            begin[2:6] = len(image).to_bytes(4, 'little')
            begin[6:10] = zlib.crc32(image).to_bytes(4, 'little')
            begin[10:12] = ((len(image) + 59) // 60).to_bytes(2, 'big')
            begin[12] = 1
            begin[13:19] = b'bl702s'
            begin[61:63] = (0x10000 >> 12).to_bytes(2, 'big')
            abort = bytes([0xf7, ID]) + bytes(62)
            with link.lock:
                rx.usb_out(bytes(begin), 64)
                assert not rx.esb_ota_relay_enable(False), "must retain the window for a held BEGIN"
                rx.usb_out(abort, 64)
            ready.value = True
            time.sleep(0.5)
            assert not rx.esb_ota_relay_is_active() and link.reboots == 2
            assert rx.esb_ota_relay_enable(False)
            assert rx.esb_ota_relay_enable(True)
            print('ABORT while held: BEGIN dropped, no session once the tracker is linked')

            # A body that no longer matches the header SHA-256: the worker reports VERIFY_FAIL after the last
            # chunk, while esb_ota.py is still in its transfer loop. It must end with its own failure message.
            bad = bytearray(uf2.read_bytes())
            bad[512 * 40 + 32] ^= 0xFF
            bad_uf2 = Path(tmp) / 'bad.uf2'
            bad_uf2.write_bytes(bad)
            code, out = tool(script, bad_uf2, '-t', ID, '-b', 'bl702s')
            assert code != 0 and f'Tracker {ID}: Verification FAILED (VERIFY_FAIL)' in out, out[-3000:]
            assert 'Traceback' not in out, out[-3000:]
            print('corrupted body: Verification FAILED (VERIFY_FAIL) reported by the tool')
        finally:
            link.close()
    print('ok')


if __name__ == '__main__':
    main()
