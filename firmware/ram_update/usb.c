#include "zc_ram_image.h"
#include <string.h>

/* Receiver engine transport: the HID IN/OUT endpoints the app enumerated, and
 * just enough EP0 for a host that still talks to a configured device. Served
 * without data stage from the host: GET_STATUS, GET_DESCRIPTOR (device,
 * configuration), GET_CONFIGURATION, GET_INTERFACE; acknowledged without data:
 * CLEAR_FEATURE, HID SET_IDLE, CDC SET_CONTROL_LINE_STATE. Everything else,
 * including any request with an OUT data stage, is STALLed. The EP0 sequence
 * follows CherryUSB's usbd_core.c over the SDK driver's completion handling. */
enum { IDLE, IN_DATA, IN_STATUS, OUT_STATUS };
static const struct zc_ram_usb *dev;
static unsigned in_ep, out_ep;
static struct {
    uint8_t setup[8], small[2], state, zlp, chunk;
    const uint8_t *p;
    unsigned left;
} ep0;
static uint8_t tx[64], scratch[64];
static bool tx_pending;

int usb_init(const struct zc_ram_usb *u)
{
    unsigned in = u->in_ep & 15u, out = u->out_ep & 15u;
    if (u->in_ep != (0x80u | in) || u->out_ep != out || !in || !out || in > 7 || out > 7 || in == out ||
        u->dev_len != 18 || u->cfg_len < 9 || u->dev_len + u->cfg_len > sizeof(u->desc) ||
        u->desc[1] != 1 || u->desc[u->dev_len + 1] != 2) return -1;
    dev = u;
    in_ep = in;
    out_ep = out;
    ep0.state = IDLE;
    tx_pending = false;
    /* The app's driver re-arms EP0 and OUT after each completion. A completion it
     * did not see is still latched in USB_INT_STS / the endpoint RDY bit. */
    usbhw_init();
    return 0;
}

static void ep0_chunk(void)
{
    ep0.chunk = ep0.left > 64 ? 64 : ep0.left;
    usbhw_write(0, ep0.p, ep0.chunk);
}

static void ep0_setup(void)
{
    const uint8_t *s = ep0.setup;
    unsigned type = s[0], req = s[1], value = s[2] | s[3] << 8, length = s[6] | s[7] << 8, n = 0;
    const uint8_t *data = ep0.small;
    bool ok = false;
    if (type == 0x80 && req == 6 && value == 0x0100) {
        data = dev->desc; n = dev->dev_len; ok = true;
    } else if (type == 0x80 && req == 6 && value == 0x0200) {
        data = dev->desc + dev->dev_len; n = dev->cfg_len; ok = true;
    } else if (type >= 0x80 && type <= 0x82 && req == 0 && length == 2) {
        ep0.small[0] = ep0.small[1] = 0; n = 2; ok = true; /* bus powered, no wakeup, not halted */
    } else if (type == 0x80 && req == 8 && length == 1) {
        ep0.small[0] = 1; n = 1; ok = true;
    } else if (type == 0x81 && req == 10 && length == 1) {
        ep0.small[0] = 0; n = 1; ok = true;
    } else if (!length && ((type <= 2 && req == 1) || (type == 0x21 && (req == 0x0a || req == 0x22)))) {
        ok = true;
    }
    if (!ok || (length && !(type & 0x80))) {
        ep0.state = IDLE;
        usbhw_stall0();
    } else if (!length) {
        ep0.state = IN_STATUS;
        usbhw_write(0, NULL, 0);
    } else {
        if (n > length) n = length;
        ep0.p = data;
        ep0.left = n;
        ep0.zlp = n < length && !(n % 64);
        ep0.state = IN_DATA;
        ep0_chunk();
    }
}

static void ep0_poll(uint32_t ev)
{
    /* A host sends SETUP only once the previous transfer is over (or abandoned). While flash
     * work blocks polling, its status completion and the next SETUP latch together; the FIFO
     * then holds the SETUP, so it is read first and the stale completion is dropped. */
    if (ev & USBHW_SETUP) {
        for (unsigned spin = 0; spin < 2000 && usbhw_busy(0); ++spin) {}
        if (usbhw_rx_count(0) == 8) {
            usbhw_read(0, ep0.setup, 8);
            ep0_setup();
        }
        return;
    }
    if (ev & USBHW_EP0_IN) {
        if (ep0.state == IN_DATA) {
            ep0.p += ep0.chunk;
            ep0.left -= ep0.chunk;
            if (ep0.left) {
                ep0_chunk();
            } else if (ep0.zlp) {
                ep0.zlp = 0;
                ep0.chunk = 0;
                usbhw_write(0, NULL, 0);
            } else {
                ep0.state = OUT_STATUS; /* host's zero-length status OUT */
                usbhw_arm(0);
            }
        } else {
            ep0.state = IDLE; /* status IN sent; ready for the next SETUP */
            usbhw_arm(0);
        }
    }
    if (ev & USBHW_EP0_OUT) {
        unsigned n = usbhw_rx_count(0);
        usbhw_read(0, scratch, n > 64 ? 64 : n);
        ep0.state = IDLE;
        usbhw_arm(0);
    }
}

int usb_poll(uint8_t out[64])
{
    uint32_t ev = usbhw_events();
    if (ev & USBHW_RESET) return USB_LOST;
    if (ev) ep0_poll(ev);
    if (tx_pending && !usbhw_busy(in_ep)) {
        usbhw_write(in_ep, tx, sizeof(tx));
        tx_pending = false;
    }
    /* The app (or the previous poll) armed OUT; RDY clears once a packet is in the FIFO. */
    if (usbhw_busy(out_ep)) return -1;
    unsigned n = usbhw_rx_count(out_ep);
    if (n > 64) n = 64;
    usbhw_read(out_ep, out, n);
    usbhw_arm(out_ep);
    return (int)n;
}

void usb_send(const uint8_t in[64])
{
    memcpy(tx, in, sizeof(tx));
    tx_pending = true;
}

bool usb_sent(void) { return !tx_pending && !usbhw_busy(in_ep); }
