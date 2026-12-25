#!/usr/bin/env python3
"""Receiver self-OTA with esb_ota.py.

    uv run --no-project --python 3.12 python firmware/tests/receiver_ota_test.py RECEIVER.bin REGION_DIR [esb_ota.py]

RECEIVER.uf2 must sit next to RECEIVER.bin (the receiver build writes both); REGION_DIR holds
region_receiver.bin and region_tracker.bin (gmake -C firmware/ram_update OUT=REGION_DIR).

    esb_ota.py -> fake hidapi -> receiver app (native): hid.c, receiver_ram_ota.c, the real OTAW
    region check on the built regions -> zc_enter_ram -> receiver RAM engine (native): receiver.c,
    usb.c, update.c, flash.c over an endpoint-level model of the BL702 USB device controller
    (EP0 SETUP/IN/OUT, HID IN 0x84 / OUT 0x05 with RDY/FIFO semantics and NAK flow control).

The engine writes a byte array standing in for the NOR flash. After a reset the model boots the
app if 0x10000 holds a boot header, otherwise it is in boot2 UF2 mode (no HID device).
"""
import builtins
import contextlib
import ctypes as C
import hashlib
import io
from pathlib import Path
import re
import runpy
import struct
import subprocess
import sys
import tempfile
import threading
import time
import types
import zlib

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import ota_tool_test as base  # noqa: E402  (stub kernel and tool runner)

PORT = base.PORT
RX = PORT / 'fork/receiver/src'
TC = base.TC
SERIAL = '000000000001'
BASE, END, SECTOR = 0x10000, 0x68000, 0x1000
IN_EP, OUT_EP = 0x84, 0x05
BOARD = 'm0sense/bl702'

APP = r'''
#define ZC_ROLE_RECEIVER 1
#include "hid.c"
static bool ota_usb;
bool zc_usb_ota_active(void) {return ota_usb;}
void select_ota_usb(void) {ota_usb = true;}
#include "receiver_ram_ota.c"
#include <zlib.h>
#include <setjmp.h>
uint32_t now;
uint8_t stored_trackers = 16;
uint64_t stored_tracker_addr[MAX_TRACKERS];
bool zc_ota_ready(uint8_t id) {return false;}
uint32_t crc32_ieee(const uint8_t *p, size_t n) {return crc32(0,p,n);}
uint32_t crc32_ieee_update(uint32_t c, const uint8_t *p, size_t n) {return crc32(c,p,n);}
static uint8_t usb_in[64]; static uint16_t in_len;
int hid_device_register(const struct device *d, const uint8_t *p, const uint16_t n,
                        const struct hid_device_ops *ops) {return 0;}
int hid_device_submit_report(const struct device *d, const uint16_t n, const uint8_t *p) {
 if(n!=64)return -1; memcpy(usb_in,p,n); in_len=n; return 0;
}
/* Platform the handoff uses. */
uint8_t usb_desc[256]; uint16_t usb_cfg_len; int radio_busy, radio_held, radio_disabled, wd_result;
int zc_usb_ota_handoff(struct zc_ram_usb *u) {
 u->in_ep=0x84; u->out_ep=0x05; u->dev_len=18; u->cfg_len=usb_cfg_len; memcpy(u->desc,usb_desc,18+usb_cfg_len); return 0;
}
int esb_radio_operation_begin(void) {if(radio_busy||radio_held)return -EBUSY; radio_held=1; return 0;}
void esb_radio_operation_end(void) {radio_held=0;}
void esb_disable(void) {radio_disabled=1;}
int zc_wd_takeover(void) {return wd_result;}
static jmp_buf jumped;
int entered; uint8_t entered_args[512]; uint32_t entered_size, entered_len, entered_entry; const uint8_t *entered_src;
void zc_enter_ram(const struct zc_ram_args *a, const uint8_t *src, uint32_t n, uint32_t entry, uint32_t size) {
 memcpy(entered_args,a,size); entered_size=size; entered_src=src; entered_len=n; entered_entry=entry;
 entered=1; longjmp(jumped,1);
}
void boot(void) {
 hid_fifo_init(); hid_ready=true; hid_ep_in_busy=0; in_len=0; entered=0; handing_off=false;
 radio_held=radio_disabled=0;
}
void usb_out(const uint8_t *p, uint16_t n) {
 if (setjmp(jumped)) return;      /* the app is gone: the engine owns RAM and USB */
 output_report_cb(hdev,n,p); hid_cmd_work_handler(NULL);
}
int usb_read(uint8_t *out) {
 send_report(NULL); int n=in_len; memcpy(out,usb_in,n); in_len=0;
 if(n) input_report_done_cb(hdev,(uint8_t*)ep_report_buffer); return n;
}
int app_radio_held(void) {return radio_held || handing_off;}
'''

FLASH_GLUE = r'''
#define OTA_BEGIN_TEST 1
#include <stdint.h>
#include <stdbool.h>
#include <time.h>
typedef struct { uint8_t bytes[84]; } spi_flash_cfg_type;
uint8_t flash_region[0x10000];  /* physical 0x68000.. as the app sees it through XIP */
static uint8_t live_cfg[84];
static uint32_t image_size;
/* Physical 0x11000 is the XIP base, as boot2 maps the app. */
#define FLASH_XIP_BASE ((uintptr_t)flash_region - (0x68000u - 0x11000u))
static uint32_t bflb_flash_get_image_offset(void) {return 0x11000;}
static uint32_t bflb_flash_get_size(void) {return 0x80000;}
static void bflb_flash_get_cfg(uint8_t **p, uint32_t *n) {*p=live_cfg; *n=sizeof(live_cfg);}
uint32_t ota_now(void) {struct timespec t; clock_gettime(CLOCK_MONOTONIC,&t); return t.tv_sec*1000000u+t.tv_nsec/1000;}
bool ota_bus_idle(void) {return true;}
uint32_t ota_image_size(void) {return image_size;}
void set_image_size(uint32_t n) {image_size=n;}
#include "esb_ota_flash.c"
'''

ENGINE = r'''
#include "zc_ram_image.h"
#include <pthread.h>
#include <setjmp.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <errno.h>
extern void worker_main(const struct zc_ram_args *);
uint8_t nor[0x80000];
int erase_us = 1500, fault_page = -1, violations, stalls;
static jmp_buf env;
static volatile long long skew;
static struct timespec t0;
uint32_t worker_us(void) {
 struct timespec t; clock_gettime(CLOCK_MONOTONIC,&t);
 return (uint32_t)((t.tv_sec-t0.tv_sec)*1000000LL + (t.tv_nsec-t0.tv_nsec)/1000 + skew);
}
void advance(uint32_t us) {skew += us;}
void worker_reset(void) {longjmp(env,1);}
int flash_init(const struct zc_ram_args *a) {return a->cfg_len == 84 ? 0 : -1;}
int erase(uint32_t a, uint32_t end) {usleep(erase_us); memset(nor+a,0xff,end-a+1); return 0;}
int write_page(uint32_t a, const uint8_t *p, uint32_t n) {
 if ((int)a == fault_page) return -1;
 for (uint32_t i=0;i<n;++i) nor[a+i] &= p[i]; return 0;
}
int read_sf(uint32_t a, uint8_t *p, uint32_t n) {memcpy(p,nor+a,n); return 0;}

/* Endpoint model. RDY (busy) = armed for OUT/SETUP, or an IN packet waiting for the host. */
static pthread_mutex_t mu = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t cv = PTHREAD_COND_INITIALIZER;
static int running;
static uint32_t events;
static struct ep {int armed, tx_ready, stalled; unsigned tx_len, rx_len; uint8_t tx[64], rx[64];} ep[8];
static unsigned in_idx = 4, out_idx = 5;
#define LOCK pthread_mutex_lock(&mu)
#define UNLOCK pthread_mutex_unlock(&mu)
void usbhw_init(void) {}
uint32_t usbhw_events(void) {
 LOCK; uint32_t e = events; events = 0; UNLOCK;
 if (!e) usleep(20);
 return e;
}
bool usbhw_busy(unsigned i) {LOCK; bool b = ep[i].armed || ep[i].tx_ready; UNLOCK; return b;}
unsigned usbhw_rx_count(unsigned i) {LOCK; unsigned n = ep[i].rx_len; UNLOCK; return n;}
void usbhw_read(unsigned i, uint8_t *p, unsigned n) {
 LOCK; if (n > ep[i].rx_len || ep[i].armed) violations++;
 memcpy(p, ep[i].rx, n < 64 ? n : 64); ep[i].rx_len = 0; UNLOCK;
}
void usbhw_write(unsigned i, const uint8_t *p, unsigned n) {
 LOCK; if (i == out_idx || n > 64 || ep[i].tx_ready) violations++;
 memcpy(ep[i].tx, p, n); ep[i].tx_len = n; ep[i].tx_ready = 1; ep[i].armed = 0; ep[i].stalled = 0;
 pthread_cond_broadcast(&cv); UNLOCK;
}
void usbhw_arm(unsigned i) {
 LOCK; if (i == in_idx || ep[i].rx_len) violations++;
 ep[i].armed = 1; ep[i].stalled = 0; pthread_cond_broadcast(&cv); UNLOCK;
}
void usbhw_stall0(void) {LOCK; ep[0].armed = 1; ep[0].stalled = 1; stalls++; pthread_cond_broadcast(&cv); UNLOCK;}

/* State the app's driver leaves: EP0 and OUT armed, maybe one app IN report still in the FIFO. */
void model_reset(int app_report_pending) {
 LOCK; memset(ep,0,sizeof(ep)); events = 0; violations = stalls = 0; skew = 0;
 ep[0].armed = 1; ep[out_idx].armed = 1;
 if (app_report_pending) {ep[in_idx].tx_ready = 1; ep[in_idx].tx_len = 64; memset(ep[in_idx].tx, 0, 64); ep[in_idx].tx[0] = 1;}
 running = 1; UNLOCK;
}
static int wait(int ms) {
 struct timespec t; clock_gettime(CLOCK_REALTIME,&t);
 t.tv_sec += ms/1000; t.tv_nsec += (ms%1000)*1000000L;
 if (t.tv_nsec >= 1000000000L) {t.tv_sec++; t.tv_nsec -= 1000000000L;}
 return pthread_cond_timedwait(&cv,&mu,&t);
}
#define WAIT_FOR(cond, ms, fail) do { while (!(cond)) { if (!running) {UNLOCK; return -2;} \
 if (wait(ms) == ETIMEDOUT && !(cond)) {UNLOCK; return fail;} } } while (0)
/* Host OUT transfer: NAKed until the device has armed the endpoint and drained the FIFO. */
int host_out(const uint8_t *p, unsigned n, int ms) {
 LOCK; WAIT_FOR(ep[out_idx].armed && !ep[out_idx].rx_len, ms, -1);
 memcpy(ep[out_idx].rx, p, n); ep[out_idx].rx_len = n; ep[out_idx].armed = 0; UNLOCK; return 0;
}
int host_in(uint8_t *p, int ms) {
 LOCK; WAIT_FOR(ep[in_idx].tx_ready, ms, 0);
 unsigned n = ep[in_idx].tx_len; memcpy(p, ep[in_idx].tx, n); ep[in_idx].tx_ready = 0; UNLOCK; return n;
}
void host_bus_reset(void) {LOCK; events |= USBHW_RESET; UNLOCK;}
/* Control transfer: SETUP, IN data (if wLength and IN), status. -1: STALL. */
int host_control(const uint8_t setup[8], uint8_t *out, int ms) {
 unsigned length = setup[6] | setup[7] << 8, got = 0;
 LOCK; memcpy(ep[0].rx, setup, 8); ep[0].rx_len = 8; ep[0].armed = ep[0].tx_ready = ep[0].stalled = 0;
 events |= USBHW_SETUP;
 if (length && (setup[0] & 0x80)) {
  for (;;) {
   WAIT_FOR(ep[0].tx_ready || ep[0].stalled, ms, -3);
   if (ep[0].stalled) {UNLOCK; return -1;}
   unsigned n = ep[0].tx_len; memcpy(out + got, ep[0].tx, n); got += n; ep[0].tx_ready = 0;
   events |= USBHW_EP0_IN;
   if (n < 64 || got >= length) break;
  }
  WAIT_FOR((ep[0].armed && !ep[0].tx_ready) || ep[0].stalled, ms, -3); /* zero-length status OUT */
  if (ep[0].stalled) {UNLOCK; return -1;}
  ep[0].rx_len = 0; ep[0].armed = 0; events |= USBHW_EP0_OUT;
 } else {
  WAIT_FOR(ep[0].tx_ready || ep[0].stalled, ms, -3);  /* status IN (or STALL) */
  if (ep[0].stalled) {UNLOCK; return -1;}
  if (ep[0].tx_len) violations++;
  ep[0].tx_ready = 0; events |= USBHW_EP0_IN;
 }
 UNLOCK; return got;
}
static struct zc_ram_receiver_args args;
int run(const uint8_t *a) {
 memcpy(&args, a, sizeof(args)); clock_gettime(CLOCK_MONOTONIC,&t0);
 int r = setjmp(env);
 if (!r) worker_main(&args.base);
 LOCK; running = 0; pthread_cond_broadcast(&cv); UNLOCK;
 return r;
}
'''


def build(tmp):
    stubs = {
        'zephyr/kernel.h': base.KERNEL,
        'globals.h': '#include <zephyr/kernel.h>\n#define MAX_TRACKERS 16\nextern uint8_t stored_trackers;\nextern uint64_t stored_tracker_addr[16];',
        'zephyr/device.h': 'struct device;\n#define DEVICE_DT_GET(...) NULL\n#define device_is_ready(...) 1',
        'connection/esb.h': '#define esb_get_stats_detailed_enabled() 0\nint esb_radio_operation_begin(void);\nvoid esb_radio_operation_end(void);',
        'esb.h': '#pragma once\n#include <stdint.h>\nstruct esb_payload {uint8_t length, pipe, noack, data[72];};\nvoid esb_disable(void);',
        'rcv_hid_cmd.h': '#define RCV_HID_TYPE_CMD_ACK 251\n#define RCV_HID_TYPE_CMD 254\n#define RCV_HID_TYPE_DEVICE_ADDR 255\n#define RCV_HID_CMD_LEN 16',
        'rcv_cmd.h': '#define rcv_cmd_process_hid(...) 0\n#define rcv_cmd_set_async_ack(...)',
        'tracker_events.h': '#define tracker_events_usb_generation() 1\n#define tracker_events_usb_reset()\n#define tracker_events_hid_valid(...) 1',
        'usb.h': '#define receiver_usb_is_enabled() 1\n#define receiver_usb_is_configured() 1\n#define receiver_usb_set_state_callback(...)',
        'app_version.h': '#define APP_VERSION_MAJOR 1\n#define APP_VERSION_MINOR 2\n#define APP_PATCHLEVEL 3',
        'app.c': APP, 'flash_glue.c': FLASH_GLUE, 'engine.c': ENGINE,
    }
    for name, text in stubs.items():
        (tmp / name).parent.mkdir(parents=True, exist_ok=True)
        (tmp / name).write_text(text)
    # Copied so their quoted includes find the stubs first (as ota_tool_test.py does with hid.c).
    (tmp / 'hid.c').write_bytes((RX / 'hid.c').read_bytes())
    own = (RX / 'receiver_ram_ota.c').read_text()
    (tmp / 'receiver_ram_ota.c').write_text(own.replace('"../../tracker/src/system/esb_ota_flash.h"',
                                                        '"esb_ota_flash.h"'))
    sysdir = PORT / 'fork/tracker/src/system'
    inc = [tmp, RX, PORT / 'platform/include', PORT / 'zcompat/include', TC / 'include', sysdir]
    defs = ['-DOTA_RAM=1', '-DOTA_REGION_ROLE=1', f'-DCONFIG_BOARD_TARGET="{BOARD}"']
    subprocess.run(['cc', '-std=gnu11', '-O2', '-shared', '-fPIC', *defs, *[f'-I{i}' for i in inc],
                    tmp / 'app.c', RX / 'esb_ota.c', tmp / 'flash_glue.c', TC / 'source/sha256.c',
                    TC / 'source/utils.c', '-lz', '-o', tmp / 'app.so'], check=True)
    ram = PORT / 'ram_update'
    subprocess.run(['cc', '-std=gnu11', '-O2', '-shared', '-fPIC', '-DZC_IN_RAM_WORKER', '-DRAM_MODEL',
                    f'-I{PORT / "platform/include"}', f'-I{TC / "include"}', tmp / 'engine.c',
                    ram / 'receiver.c', ram / 'usb.c', ram / 'update.c', ram / 'flash.c',
                    TC / 'source/sha256.c', TC / 'source/utils.c', '-lpthread', '-o', tmp / 'engine.so'], check=True)
    app, eng = C.CDLL(str(tmp / 'app.so')), C.CDLL(str(tmp / 'engine.so'))
    eng.host_out.argtypes = [C.c_char_p, C.c_uint, C.c_int]
    eng.host_in.argtypes = [C.c_void_p, C.c_int]
    eng.host_control.argtypes = [C.c_char_p, C.c_void_p, C.c_int]
    eng.run.argtypes = [C.c_char_p]
    eng.advance.argtypes = [C.c_uint32]
    app.usb_out.argtypes = [C.c_char_p, C.c_uint16]
    app.set_image_size.argtypes = [C.c_uint32]
    return app, eng


def old_image(n=0x9000):
    """A canonical app image other than the one being installed."""
    body = (bytes(range(7, 250)) * (n // 243 + 1))[:n - SECTOR]
    h = bytearray(SECTOR)
    h[:4] = b'BFNP'
    struct.pack_into('<4I', h, 0x74, 0x30310, len(body), 0x23000000, SECTOR)
    h[0x84:0xa4] = hashlib.sha256(body).digest()
    struct.pack_into('<I', h, 0xac, zlib.crc32(h[:0xac]))
    return bytes(h) + body


DEVICE = bytes([18, 1, 0, 2, 0xef, 2, 1, 64, 0x09, 0x12, 0x90, 0x76, 0, 1, 1, 2, 3, 1])
CONFIG = bytes([9, 2, 107, 0, 3, 1, 0, 0x80, 50]) + bytes(range(98))  # contents only echoed


class Sim:
    def __init__(self, app, eng, region):
        self.app, self.eng, self.lock = app, eng, threading.RLock()
        self.nor = (C.c_uint8 * 0x80000).in_dll(eng, 'nor')
        self.region = (C.c_uint8 * 0x10000).in_dll(app, 'flash_region')
        C.memmove(C.addressof((C.c_uint8 * 256).in_dll(app, 'usb_desc')), DEVICE + CONFIG, len(DEVICE + CONFIG))
        C.c_uint16.in_dll(app, 'usb_cfg_len').value = len(CONFIG)
        self.mode, self.resets, self.preload, self.thread = 'app', 0, False, None
        self.handles = []  # open hidapi handles; the OS polls interrupt IN and queues per handle
        self.flash(old_image(), region)

    def flash(self, img, region):
        """Factory/boot2 UF2 writes: app image at 0x10000, region at 0x68000, then power on."""
        C.memset(self.nor, 0xa5, 0x80000)
        self.write(BASE, img)
        self.set_region(region)
        self.boot()

    def write(self, addr, data):
        C.memmove(C.addressof(self.nor) + addr, data, len(data))

    def set_region(self, region):
        C.memset(C.addressof(self.nor) + END, 0xff, 0x10000)  # the region partition, erased then written
        self.write(END, region)
        self.above = bytes(self.nor[END:])
        C.memset(self.region, 0xff, 0x10000)
        C.memmove(self.region, region, len(region))

    def boot(self):
        with self.lock:
            if bytes(self.nor[BASE:BASE + 4]) == b'BFNP':
                self.app.set_image_size(struct.unpack_from('<I', bytes(self.nor[BASE + 0x78:BASE + 0x7c]))[0] + SECTOR)
                self.app.boot()
                self.mode = 'app'
            else:
                self.mode = 'boot2'  # UF2 mass storage, no HID device

    def _engine(self):
        assert C.c_uint32.in_dll(self.app, 'entered_size').value == 432
        src = C.cast(C.c_void_p.in_dll(self.app, 'entered_src'), C.c_void_p).value
        assert src == C.addressof(self.region) + 64, 'engine copied from the region binary'
        assert C.c_uint32.in_dll(self.app, 'entered_len').value == struct.unpack_from('<I', bytes(self.region[8:12]))[0]
        assert C.c_int.in_dll(self.app, 'radio_disabled').value == 1
        args = bytes((C.c_uint8 * 432).in_dll(self.app, 'entered_args'))
        self.eng.model_reset(1 if self.preload else 0)
        self.mode = 'engine'
        done = threading.Event()

        def run():
            self.eng.run(args)
            done.set()
            poller.join()
            with self.lock:
                self.resets += 1
                self.boot()

        def poll_in():
            buf = C.create_string_buffer(64)
            while not done.is_set():
                k = self.eng.host_in(buf, 20)
                if k > 0:
                    with self.lock:
                        for h in self.handles:
                            h.inq = (h.inq + [buf.raw[:k]])[-64:]  # hidraw keeps 64
                elif k == -2:
                    break
        poller = threading.Thread(target=poll_in, daemon=True)
        poller.start()
        self.thread = threading.Thread(target=run, daemon=True)
        self.thread.start()

    def wait_reset(self, resets, timeout=10):
        end = time.monotonic() + timeout
        while self.resets < resets and time.monotonic() < end:
            time.sleep(0.01)
        assert self.resets == resets, (self.resets, resets)
        assert C.c_int.in_dll(self.eng, 'violations').value == 0, 'engine broke endpoint rules'

    def hid(self):
        sim = self

        class Device:
            def __init__(self):
                self.inq = []

            def open_path(self, path):
                assert sim.mode != 'boot2'
                with sim.lock:
                    sim.handles.append(self)

            def open(self, vid, pid): self.open_path(b'sim')
            def set_nonblocking(self, on): pass

            def close(self):
                with sim.lock:
                    if self in sim.handles:
                        sim.handles.remove(self)
            def get_product_string(self): return 'DangoFBT-Receiver'

            def write(self, data):
                assert data[0] == 0 and len(data) == 65
                with sim.lock:
                    mode = sim.mode
                    if mode == 'app':
                        sim.app.usb_out(bytes(data[1:]), 64)
                        if C.c_int.in_dll(sim.app, 'entered').value:
                            sim._engine()
                        return 65
                if mode == 'engine':
                    return 65 if sim.eng.host_out(bytes(data[1:]), 64, 5000) == 0 else -1
                return -1

            def read(self, n, timeout_ms=0):
                end = time.monotonic() + timeout_ms / 1000
                buf = C.create_string_buffer(64)
                while True:
                    with sim.lock:
                        if self.inq:
                            return list(self.inq.pop(0))
                        k = sim.app.usb_read(buf) if sim.mode == 'app' else 0
                    if k > 0:
                        return list(buf.raw[:k])
                    if time.monotonic() >= end:
                        return []
                    time.sleep(0.001)

        return types.SimpleNamespace(
            device=Device,
            enumerate=lambda vid=0, pid=0: [] if sim.mode == 'boot2' else
            [{'path': b'sim', 'serial_number': SERIAL, 'product_string': 'DangoFBT'}])


def control(eng, setup, length=None):
    out = C.create_string_buffer(512)
    n = eng.host_control(bytes(setup), out, 3000)
    return None if n == -1 else out.raw[:n] if n >= 0 else ('error', n)


def ep0_checks(sim, results):
    """A host poking EP0 while DATA streams: served requests and STALLs."""
    eng = sim.eng
    try:
        while sim.mode != 'engine':
            time.sleep(0.001)
        time.sleep(0.2)
        results['status'] = control(eng, [0x80, 0, 0, 0, 0, 0, 2, 0])
        results['device'] = control(eng, [0x80, 6, 0, 1, 0, 0, 0x40, 0])
        results['config9'] = control(eng, [0x80, 6, 0, 2, 0, 0, 9, 0])
        results['config'] = control(eng, [0x80, 6, 0, 2, 0, 0, 0xff, 0])
        results['configuration'] = control(eng, [0x80, 8, 0, 0, 0, 0, 1, 0])
        results['set_idle'] = control(eng, [0x21, 0x0a, 0, 0, 2, 0, 0, 0])
        results['string'] = control(eng, [0x80, 6, 3, 3, 0x09, 0x04, 0xff, 0])
        results['set_address'] = control(eng, [0x00, 5, 9, 0, 0, 0, 0, 0])
        results['line_coding'] = control(eng, [0x21, 0x20, 0, 0, 0, 0, 7, 0])
        results['status_after_stall'] = control(eng, [0x82, 0, 0, 0, 0x84, 0, 2, 0])
    except Exception as e:  # report in the main thread
        results['error'] = e


def main():
    global BOARD
    binfile, regions = Path(sys.argv[1]), Path(sys.argv[2])
    script = Path(sys.argv[3] if len(sys.argv) > 3 else PORT.parent / 'tools/esb_ota.py')
    image, uf2 = binfile.read_bytes(), binfile.with_suffix('.uf2')
    if b'dangofbt_receiver_pcb2/bl702\0' in image:
        BOARD = 'dangofbt_receiver_pcb2/bl702'
    assert BOARD.encode() + b'\0' in image, 'unrecognized receiver target'
    rx_region = (regions / 'region_receiver.bin').read_bytes()
    trk_region = (regions / 'region_tracker.bin').read_bytes()
    assert rx_region[52] == 1 and trk_region[52] == 0, 'region role bytes'

    sys.modules['hid'] = types.SimpleNamespace()
    lib = runpy.run_path(str(script), run_name='esb_ota_lib')
    with contextlib.redirect_stdout(io.StringIO()):
        fw = lib['parse_firmware'](uf2, 0x1000)
    assert fw.base_address == BASE and fw.data == image and fw.crc32 == zlib.crc32(image)
    print(f'uf2: base 0x{BASE:x}, {len(image)} bytes, CRC32 0x{fw.crc32:08x} == .bin')

    with tempfile.TemporaryDirectory() as tmp:
        app, eng = build(Path(tmp))
        sim = Sim(app, eng, rx_region)
        sys.modules['hid'] = sim.hid()
        old = old_image()

        def tool(*argv):
            return base.tool(script, *argv)

        def client():
            ns = runpy.run_path(str(script), run_name='esb_ota_lib')
            with contextlib.redirect_stdout(io.StringIO()):
                return ns['OTAClient'](b'sim'), ns

        def untouched_outside():
            assert bytes(sim.nor[:BASE]) == b'\xa5' * BASE, '0x0..0xFFFF changed'
            assert bytes(sim.nor[END:]) == sim.above, '0x68000.. (region, storage) changed'

        def recover():  # boot2 UF2 drag and drop of the old image
            assert sim.mode == 'boot2'
            code, out = tool('--receiver-info')
            assert code == 1 and 'No DangoFBT-Receiver found' in out, out
            sim.flash(old, rx_region)

        code, out = tool('--receiver-info')
        assert code == 0, out
        for want in ('Firmware Version: 1.2.3', f'Firmware Size:   {len(old)} bytes', 'Bootloader:      none',
                     'OTA Protocol:    v1', f'Board Target:    {BOARD}', 'Flash Base:      0x00010000'):
            assert want in out, (want, out)
        assert re.search(r'Build Date:      20\d\d-\d\d-\d\d \d\d:\d\d:\d\d', out), out
        print(f'--receiver-info: 1.2.3, size {len(old)}, bootloader none, protocol v1, {BOARD}, 0x10000')

        code, out = tool(uf2, '--receiver-update', '-b', BOARD)
        assert code == 1 and 'Receiver rejected OTA (ERROR)' in out, out[-2000:]
        assert sim.mode == 'app' and not app.app_radio_held() and not sim.resets
        assert bytes(sim.nor[BASE:BASE + len(old)]) == old
        print('Dual CDC mode refused BEGIN before taking the radio or touching flash')
        app.select_ota_usb()
        sim.set_region(trk_region)
        code, out = tool(uf2, '--receiver-update', '-b', BOARD)
        assert code == 1 and 'Receiver rejected OTA (ERROR)' in out, out[-2000:]
        assert sim.mode == 'app' and sim.resets == 0 and not app.app_radio_held()
        assert bytes(sim.nor[BASE:BASE + len(old)]) == old
        sim.set_region(rx_region)
        print('tracker region at 0x68000: BEGIN refused (ERROR), app keeps running, radio released')

        code, out = tool(uf2, '--receiver-update', '-b', 'bl702s')
        assert code == 1 and 'Receiver rejected OTA (BOARD_MISMATCH)' in out, out[-2000:]
        assert sim.mode == 'app' and sim.resets == 0
        print('wrong -b: Receiver rejected OTA (BOARD_MISMATCH)')

        # Full update. The app's last IN report is still in the FIFO at entry; a host pokes EP0 meanwhile.
        sim.preload, results = True, {}
        poke = threading.Thread(target=ep0_checks, args=(sim, results), daemon=True)
        poke.start()
        start = time.monotonic()
        code, out = tool(uf2, '--receiver-update')
        took = time.monotonic() - start
        poke.join(10)
        sim.preload = False
        for want in (f'Board Target: {BOARD}', 'Receiver ready', 'CRC32 verified OK', 'Receiver OTA update completed!'):
            assert want in out, (want, out[-3000:])
        assert 'Error' not in out and 'Traceback' not in out, out[-3000:]
        sim.wait_reset(1)
        assert sim.mode == 'app' and bytes(sim.nor[BASE:BASE + len(image)]) == image
        erased = BASE + -(-len(image) // SECTOR) * SECTOR  # whole sectors are erased
        assert bytes(sim.nor[BASE + len(image):erased]) == b'\xff' * (erased - BASE - len(image))
        assert bytes(sim.nor[erased:END]) == b'\xa5' * (END - erased), 'beyond the image'
        untouched_outside()
        assert 'error' not in results, results.get('error')
        assert results['status'] == b'\0\0' and results['device'] == DEVICE and results['config9'] == CONFIG[:9]
        assert results['config'] == CONFIG and results['configuration'] == b'\x01' and results['set_idle'] == b''
        assert results['string'] is None and results['set_address'] is None and results['line_coding'] is None
        assert results['status_after_stall'] == b'\0\0'
        code, out = tool('--receiver-info')
        assert f'Firmware Size:   {len(image)} bytes' in out, out
        print(f'--receiver-update: READY, {len(image)} B streamed, CRC32 verified OK, activated, reset into '
              f'the new app ({took:.1f} s); 0x0-0xFFFF and the region untouched')
        print('  EP0 during transfer: GET_STATUS, GET_DESCRIPTOR device/config(9, full), GET_CONFIGURATION, '
              'SET_IDLE served; string, SET_ADDRESS, OUT data stage STALLed')

        # Body no longer matches the header SHA-256 (CRC32 of the sent data matches).
        sim.flash(old, rx_region)
        bad = bytearray(uf2.read_bytes())
        bad[512 * 40 + 32] ^= 0xFF
        bad_uf2 = Path(tmp) / 'bad.uf2'
        bad_uf2.write_bytes(bad)
        code, out = tool(bad_uf2, '--receiver-update', '-b', BOARD)
        assert code == 1 and 'Verification FAILED (VERIFY_FAIL)' in out and 'Traceback' not in out, out[-3000:]
        sim.wait_reset(2)
        assert sim.mode == 'boot2' and bytes(sim.nor[BASE:BASE + 4]) == b'\xff' * 4
        untouched_outside()
        recover()
        print('corrupted body: Verification FAILED (VERIFY_FAIL), tool ABORT, header erased -> boot2 UF2, recovered')

        # ABORT from the CLI (0xFF) after the first sector: the old header is already gone.
        c, ns = client()
        total = (len(image) + 59) // 60
        c.send_begin(0xFE, len(image), zlib.crc32(image), total, BOARD, BASE)
        assert c.wait_for_status(0xFE, {1}, 5)['status'] == 1
        for seq in range(100):
            c.send_data(0xFE, seq, image[seq * 60:seq * 60 + 60])
        code, out = tool('--abort')
        assert code == 0 and 'Abort sent.' in out
        st = c.wait_for_status(0xFE, {0x10}, 5)
        assert st and st['status'] == 0x10, st
        sim.wait_reset(3)
        assert sim.mode == 'boot2'
        untouched_outside()
        recover()
        print('esb_ota.py --abort after 6000 B: ERROR, header erased -> boot2 UF2, recovered')

        # ABORT 0xFE inside the first sector: the old image is intact and boots.
        c, ns = client()
        c.send_begin(0xFE, len(image), zlib.crc32(image), total, BOARD, BASE)
        assert c.wait_for_status(0xFE, {1}, 5)
        for seq in range(10):
            c.send_data(0xFE, seq, image[seq * 60:seq * 60 + 60])
        c.send_abort(0xFE)
        assert c.wait_for_status(0xFE, {0x10}, 5)
        sim.wait_reset(4)
        assert sim.mode == 'app' and bytes(sim.nor[BASE:BASE + len(old)]) == old
        print('ABORT 0xFE after 600 B: ERROR, old app untouched and booted')

        # DATA gap: SEQ_ERROR. Then the host stays silent: reset after the linger.
        c, ns = client()
        c.send_begin(0xFE, len(image), zlib.crc32(image), total, BOARD, BASE)
        assert c.wait_for_status(0xFE, {1}, 5)
        c.send_data(0xFE, 0, image[:60])
        c.send_data(0xFE, 2, image[120:180])
        assert c.wait_for_status(0xFE, {0x14}, 5)
        eng.advance(4000000)
        sim.wait_reset(5)
        assert sim.mode == 'app' and bytes(sim.nor[BASE:BASE + len(old)]) == old
        print('DATA gap: SEQ_ERROR, reset after 3 s of host silence, old app booted')

        # VERIFY_OK but no ACTIVATE: 20 s idle timeout.
        c, ns = client()
        c.send_begin(0xFE, len(image), zlib.crc32(image), total, BOARD, BASE)
        assert c.wait_for_status(0xFE, {1}, 5)
        for seq in range(total):
            c.send_data(0xFE, seq, image[seq * 60:seq * 60 + 60])
        c.send_verify(0xFE)
        assert c.wait_for_status(0xFE, {3}, 10)
        eng.advance(21000000)
        assert c.wait_for_status(0xFE, {0x15}, 5), 'TIMEOUT'
        eng.advance(4000000)
        sim.wait_reset(6)
        assert sim.mode == 'boot2'
        recover()
        print('VERIFY_OK without ACTIVATE: TIMEOUT after 20 s idle -> boot2 UF2, recovered')

        # Flash program failure: the tool sees FLASH_ERROR in its transfer loop; the engine keeps
        # draining DATA (no blocked writes), then resets.
        C.c_int.in_dll(eng, 'fault_page').value = BASE + 0x3000
        code, out = tool(uf2, '--receiver-update', '-b', BOARD)
        C.c_int.in_dll(eng, 'fault_page').value = -1
        assert code == 1 and 'Error: FLASH_ERROR' in out, out[-2000:]
        eng.advance(4000000)
        sim.wait_reset(7)
        assert sim.mode == 'boot2'
        recover()
        print('flash program failure: tool reports FLASH_ERROR, engine drains and resets -> boot2 UF2')

        # USB bus reset mid-transfer: the tool's handle is gone; reset at once.
        c, ns = client()
        c.send_begin(0xFE, len(image), zlib.crc32(image), total, BOARD, BASE)
        assert c.wait_for_status(0xFE, {1}, 5)
        for seq in range(80):
            c.send_data(0xFE, seq, image[seq * 60:seq * 60 + 60])
        eng.host_bus_reset()
        sim.wait_reset(8)
        assert sim.mode == 'boot2'
        recover()
        print('USB bus reset after 4800 B: engine resets -> boot2 UF2, recovered')
    print('ok')


if __name__ == '__main__':
    main()
