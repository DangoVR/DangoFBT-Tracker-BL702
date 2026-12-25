#include "zc_ram_image.h"
#include <string.h>

/* Receiver RAM engine: esb_ota.py receiver self-OTA (id 0xFE, HID reports 0xF0..0xF7,
 * protocol 1) on the USB device the app enumerated. The tool streams DATA packets
 * back to back without retransmission; the OUT endpoint NAKs while flash is busy.
 *   STATUS READY on entry, RECEIVING with next_seq while data arrives (at most every 100 ms)
 *   all data in: verify; VERIFY answers VERIFY_OK or VERIFY_FAIL (RECEIVING until then)
 *   ACTIVATE after VERIFY_OK: write the boot header last, COMPLETE, reset
 *   ABORT (0xFE or 0xFF): ERROR, reset. A gap in DATA is SEQ_ERROR.
 * Terminal results are repeated to any report until the host stays silent for 3 s. */
enum { QUERY_INFO = 0xf0, FW_INFO, BEGIN, DATA, STATUS, VERIFY, ACTIVATE, ABORT };
#define SEQ_ERROR 0x14 /* upstream OTA_STATUS_SEQ_ERROR */
#define IDLE_US 20000000u
#define LINGER_US 3000000u
#define REPORT_US 100000u

static uint32_t image_len, last_report;
static unsigned next;
static uint8_t report[64], scratch[64];

static void put_status(uint8_t status)
{
    uint32_t bytes = next * ZC_OTA_DATA < image_len ? next * ZC_OTA_DATA : image_len;
    memset(report, 0, sizeof(report));
    report[0] = STATUS;
    report[1] = ZC_RAM_RECEIVER_ID;
    report[2] = status;
    report[3] = next >> 8; /* big endian, as esb_ota.py parse_status */
    report[4] = next;
    for (unsigned i = 0; i < 4; ++i) report[5 + i] = bytes >> (8 * i);
    report[10] = 1; /* targets */
    usb_send(report);
    last_report = worker_us();
}

/* Deliver the last report (bounded), then reset. */
static _Noreturn void finish(uint8_t status)
{
    put_status(status);
    for (uint32_t t = worker_us(); !usb_sent() && worker_us() - t < 200000u;)
        if (usb_poll(scratch) == USB_LOST) break;
    worker_reset();
}

static bool live(uint8_t s) { return s == ZC_OTA_READY || s == ZC_OTA_RECEIVING || s == ZC_OTA_VERIFY_OK; }

/* Interrupts stay disabled for the whole session: any trap is a fault. */
#ifndef RAM_MODEL
__attribute__((interrupt("machine")))
#endif
void worker_irq(void) { worker_reset(); }

_Noreturn void worker_main(const struct zc_ram_args *a)
{
#ifndef RAM_MODEL
    if ((uintptr_t)a != ZC_RAM_ARGS_ADDR) worker_reset();
#endif
    const struct zc_ram_receiver_args *r = (const struct zc_ram_receiver_args *)a;
    if (!a->session || a->id != ZC_RAM_RECEIVER_ID || usb_init(&r->usb)) worker_reset();
    image_len = a->image_len;
    next = 0;
    const unsigned total = (image_len + ZC_OTA_DATA - 1) / ZC_OTA_DATA;
    uint8_t status = ZC_OTA_READY, verified = 0; /* verified: result held until VERIFY */
    if (image_len <= SECTOR || image_len > ZC_APP_MAX) status = ZC_OTA_SIZE_ERROR;
    else if (flash_init(a)) status = ZC_OTA_FLASH_ERROR;
    progress();
    put_status(status);
    uint32_t heard = worker_us();
    uint8_t p[64];
    for (;;) {
        if (live(status) && idle_us() >= IDLE_US) {
            put_status(status = ZC_OTA_TIMEOUT);
            heard = worker_us(); /* linger from here */
        }
        if (!live(status) && worker_us() - heard >= LINGER_US) finish(status);
        int n = usb_poll(p);
        if (n == USB_LOST) worker_reset(); /* bus reset: the tool's handle is gone */
        if (n < 0) continue;
        if (n != 64 || p[0] < QUERY_INFO || p[0] > ABORT) continue;
        if (p[1] != ZC_RAM_RECEIVER_ID && !(p[0] == ABORT && p[1] == 0xff)) continue;
        heard = worker_us(); /* only OTA reports for us keep a terminal state lingering */
        if (p[0] == ABORT) finish(ZC_OTA_ERROR);
        if (!live(status) || (p[0] != DATA && p[0] != VERIFY && p[0] != ACTIVATE)) {
            put_status(status); /* repeat the current state (BEGIN, terminal results) */
            continue;
        }
        if (p[0] == VERIFY) {
            if (verified) status = verified;
            put_status(status);
            continue;
        }
        if (p[0] == ACTIVATE) {
            if (status != ZC_OTA_VERIFY_OK) { put_status(status); continue; }
            finish(update_commit(a) ? ZC_OTA_FLASH_ERROR : ZC_OTA_COMPLETE);
        }
        unsigned seq = p[2] << 8 | p[3];
        if (verified || seq < next) continue; /* duplicate */
        if (seq > next) { put_status(status = SEQ_ERROR); continue; }
        uint32_t off = next * ZC_OTA_DATA;
        unsigned len = image_len - off < ZC_OTA_DATA ? image_len - off : ZC_OTA_DATA;
        int err = update_consume(off, p + 4, len, image_len);
        if (err) {
            put_status(status = err == UPDATE_FORMAT ? ZC_OTA_SIZE_ERROR : ZC_OTA_FLASH_ERROR);
            continue;
        }
        progress();
        status = ZC_OTA_RECEIVING;
        if (++next == total) {
            err = update_verify(a, true);
            if (err == UPDATE_FLASH) status = ZC_OTA_FLASH_ERROR;
            else verified = err == UPDATE_CHECKED ? ZC_OTA_VERIFY_OK : ZC_OTA_VERIFY_FAIL;
            progress(); /* VERIFY_OK then waits up to 20 s for ACTIVATE */
            put_status(status);
        } else if (worker_us() - last_report >= REPORT_US) {
            put_status(status);
        }
    }
}
