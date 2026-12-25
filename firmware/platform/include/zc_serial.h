/* Attached console. Keep PING/PONG at 13 bytes, including the clock sample.
 * A normal PING advertises [magic, applied TDMA epoch, session, next input].
 * Only a matching schedule may substitute the four PONG configuration bytes:
 * [session, OPEN, 0, 0], [session, index, char, char] or [session, ACK, output LE16].
 * Input indexes count pairs modulo 128. NUL terminates a line. An accepted
 * fragment advances the index exactly once, even if either packet is lost.
 * Output is a private record [session, offset LE16, count, 10 bytes]. */
#ifndef ZC_SERIAL_H
#define ZC_SERIAL_H
#include "zc_wire.h"
#include <string.h>

enum {
    ZC_SERIAL_MAGIC = 0xd7, ZC_SERIAL_PONG = 0x7e, ZC_SERIAL_DATA = 0xb7,
    ZC_SERIAL_OPEN = 0xfe, ZC_SERIAL_ACK = 0xff, ZC_SERIAL_LINE = 128,
    ZC_SERIAL_BYTES = 10, ZC_SERIAL_RECORD = 4 + ZC_SERIAL_BYTES,
    ZC_SERIAL_TIMEOUT = 6500
};

/* Append only. Two bytes suffice for common commands, including the terminator. */
static const char *const zc_shortcuts[] = {
    "info", "sensor", "battery", "uptime", "ping", "ping stats", "tdma", "tdma stats",
    "scan", "calibrate", "calibrate acc", "6-side", "mag", "mag on", "mag off", "mag cal",
    "wom timeout", "reboot", "shutdown", "reset all", "test on", "test off", "help"
};

struct zc_serial_input {
    uint8_t session, index, used;
    char line[ZC_SERIAL_LINE];
};

static inline uint8_t zc_serial_next(uint8_t index) { return (index + 1) & 127; }

/* Deliver only whole, ordered lines. Leave the last pair pending on queue
 * backpressure. The sender never transmits a new line until this one is accepted. */
static inline bool zc_serial_input_pair(struct zc_serial_input *in, const uint8_t p[4],
                                       bool (*enqueue)(const char *))
{
    if (!in->session || p[0] != in->session || p[1] != in->index) return false;
    unsigned n = in->used;
    if (p[2] >= 128) {
        unsigned i = p[2] - 128;
        if (n || p[3] || i >= sizeof(zc_shortcuts)/sizeof(*zc_shortcuts) || !enqueue(zc_shortcuts[i]))
            return false;
    } else {
        for (unsigned i = 2; i < 4; i++) {
            if (!p[i]) {
                if (i == 2 && p[3]) return false;
                in->line[n] = 0;
                if (!enqueue(in->line)) return false;
                n = 0;
                break;
            }
            if (p[i] < 32 || p[i] > 126 || n >= sizeof(in->line)-1) return false;
            in->line[n++] = p[i];
        }
    }
    in->used = n;
    in->index = zc_serial_next(in->index);
    return true;
}

#ifdef ZC_ROLE_RECEIVER
void zc_serial_attach(int id);
void zc_serial_forget(uint8_t id);
void zc_serial_dtr(bool active);
void zc_serial_rx(const uint8_t *data, unsigned n);
unsigned zc_serial_read(uint8_t *dest, unsigned cap);
void zc_serial_tick(void);
bool zc_serial_offer(uint8_t id, const uint8_t ping[4], uint8_t pong[4]);
void zc_serial_output(uint8_t id, const uint8_t record[ZC_SERIAL_RECORD]);
bool zc_usb_ota_mode(bool enable);
bool zc_usb_ota_active(void);
#else
void zc_serial_ping(uint8_t epoch, uint8_t ping[4]);
void zc_serial_pong(const uint8_t pong[4]);
void zc_serial_disconnect(void);
bool zc_serial_active(void);
bool zc_serial_pending(void);
bool zc_serial_record(uint8_t record[ZC_SERIAL_RECORD]);
void zc_serial_sent(const uint8_t record[ZC_SERIAL_RECORD]);
bool zc_console_enqueue(const char *line);
void zc_console_new_session(void);
#endif
#endif
