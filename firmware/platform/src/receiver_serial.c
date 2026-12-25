/* The receiver owns the terminal, retries and USB backpressure. The radio
 * callback only exchanges four bytes and never waits for the host. */
#include <zephyr/kernel.h>
#include "zc_serial.h"

/* One active session. A power of two divides the 16-bit wire offset space,
 * so indexing stays continuous across wrap. No per-tracker allocation. */
#define REPLY_WINDOW 512u
_Static_assert(REPLY_WINDOW >= ZC_SERIAL_BYTES && REPLY_WINDOW <= 32768u &&
               (REPLY_WINDOW & (REPLY_WINDOW - 1)) == 0, "Invalid console reply window");

/* Keep the nonzero sentinel separate. The linker's zero-fill section can
 * then hold the line, echo and reorder buffers without a flash copy. */
static int attached_tracker = -1;
static struct {
    bool open, online, waiting, in_flight, overflow, skip_lf;
    uint8_t session, index, pos, len;
    uint16_t received, head, tail;
    uint32_t last;
    char line[ZC_SERIAL_LINE];
    uint8_t output[512]; /* local messages and echo stay independent of radio loss */
    uint8_t reply[REPLY_WINDOW];
    uint8_t present[REPLY_WINDOW / 8];
} terminal;

/* All state is serialized by irq_lock (the PONG builder is already in IRQ context). */
static bool emit(const void *p, unsigned n)
{
    if (n > sizeof(terminal.output) - (uint16_t)(terminal.head - terminal.tail)) return false;
    const uint8_t *b = p;
    while (n--) terminal.output[terminal.head++ % sizeof(terminal.output)] = *b++;
    return true;
}
#define say(s) (void)emit(s, sizeof(s)-1)

static void restart(int target, bool open)
{
    attached_tracker = target;
    terminal.open = open;
    terminal.online = terminal.waiting = terminal.in_flight = terminal.overflow = terminal.skip_lf = false;
    terminal.len = terminal.pos = terminal.index = 0;
    terminal.head = terminal.tail = terminal.received = 0;
    memset(terminal.present, 0, sizeof(terminal.present));
    terminal.last = k_uptime_get_32();
    if (!open) return;
    if (target < 0) say("Detached. Use attach <id> on the main port.\r\n");
    else {
        if (!++terminal.session) ++terminal.session;
        say("Connecting to tracker...\r\n");
    }
}

void zc_serial_attach(int id)
{
    unsigned key = irq_lock();
    restart(id, terminal.open);
    irq_unlock(key);
}

void zc_serial_forget(uint8_t id)
{
    unsigned key = irq_lock();
    if (attached_tracker == id) restart(-1, terminal.open);
    irq_unlock(key);
}

void zc_serial_dtr(bool active)
{
    unsigned key = irq_lock();
    if (active != terminal.open) restart(attached_tracker, active);
    irq_unlock(key);
}

static void lost(void)
{
    restart(-1, terminal.open);
    say("Link lost. Check tracker state before retrying a command.\r\n");
}

void zc_serial_tick(void)
{
    unsigned key = irq_lock();
    if (terminal.open && attached_tracker >= 0 && k_uptime_get_32() - terminal.last > ZC_SERIAL_TIMEOUT) lost();
    irq_unlock(key);
}

static void submit(void)
{
    terminal.line[terminal.len] = 0;
    if (terminal.overflow) {
        say("Invalid or overlong line discarded.\r\n");
    } else if (!terminal.online) {
        say("Tracker not ready.\r\n");
    } else if (terminal.len) {
        /* All supported commands are case insensitive. */
        for (unsigned i = 0; i < terminal.len; ++i)
            if (terminal.line[i] >= 'A' && terminal.line[i] <= 'Z') terminal.line[i] += 'a'-'A';
        if (!strcmp(terminal.line, "detach")) {
            restart(-1, true);
            return;
        }
        for (unsigned i = 0; i < sizeof(zc_shortcuts)/sizeof(*zc_shortcuts); ++i) {
            if (!strcmp(terminal.line, zc_shortcuts[i])) {
                terminal.line[0] = (char)(128+i);
                terminal.len = 1;
                break;
            }
        }
        terminal.pos = 0;
        terminal.waiting = true;
        return;
    }
    terminal.len = 0;
    terminal.overflow = false;
}

void zc_serial_rx(const uint8_t *data, unsigned n)
{
    while (n--) {
        uint8_t c = *data++;
        unsigned key = irq_lock();
        bool skip = terminal.skip_lf && c == '\n';
        terminal.skip_lf = c == '\r';
        if (!skip && terminal.open) {
            if (terminal.waiting) {
                /* Never run the suffix of a pasted line once the queue opens. */
                terminal.overflow = true;
                if (c == '\r' || c == '\n') {
                    say("Busy. Line discarded.\r\n");
                    terminal.overflow = false;
                }
            } else if (c == '\r' || c == '\n') {
                say("\r\n");
                submit();
            } else if (c == 8 || c == 127) {
                if (terminal.len) {
                    --terminal.len;
                    say("\b \b");
                }
            } else if (c < 32 || c > 126 || terminal.len >= sizeof(terminal.line)-1) {
                terminal.overflow = true;
            } else {
                terminal.line[terminal.len++] = c;
                emit(&c, 1);
            }
        }
        irq_unlock(key);
    }
}

unsigned zc_serial_read(uint8_t *dest, unsigned cap)
{
    unsigned key = irq_lock();
    unsigned n = 0;
    while (terminal.open && terminal.head != terminal.tail && n < cap)
        dest[n++] = terminal.output[terminal.tail++ % sizeof(terminal.output)];
    /* Acknowledge only the contiguous prefix handed to USB. On backpressure
     * the USB task retains its staged bytes and won't ask for another chunk. */
    while (terminal.online && n < cap) {
        unsigned pos = terminal.received % REPLY_WINDOW;
        uint8_t bit = 1u << (pos % 8);
        if (!(terminal.present[pos / 8] & bit)) break;
        dest[n++] = terminal.reply[pos];
        terminal.present[pos / 8] &= ~bit;
        terminal.received++;
    }
    irq_unlock(key);
    return n;
}

bool zc_serial_offer(uint8_t id, const uint8_t ping[4], uint8_t pong[4])
{
    if (!terminal.open || id != attached_tracker || ping[0] != ZC_SERIAL_MAGIC) return false;
    terminal.last = k_uptime_get_32();
    if (!terminal.online && !terminal.in_flight && terminal.session == ping[2]) {
        if (!++terminal.session) ++terminal.session;
    }
    /* A declined offer must leave the normal PONG and its CRC intact. */
    if (ping[2] != terminal.session) {
        if (terminal.online) {
            lost(); /* never replay a command across a tracker reboot */
            return false;
        }
        terminal.in_flight = true;
        pong[0] = terminal.session;
        pong[1] = ZC_SERIAL_OPEN;
        pong[2] = pong[3] = 0;
        return true;
    }
    if (!terminal.online) {
        terminal.online = true;
        terminal.in_flight = false;
        say("Attached. Type help for tracker commands.\r\n");
    }
    if (terminal.in_flight && ping[3] == zc_serial_next(terminal.index)) {
        terminal.index = ping[3];
        terminal.in_flight = false;
        terminal.pos += 2;
        if (terminal.pos > terminal.len) {
            terminal.waiting = false;
            terminal.len = terminal.pos = 0;
        }
    }
    if (ping[3] != terminal.index) {
        lost();
        return false;
    }
    pong[0] = terminal.session;
    if (terminal.waiting) {
        pong[1] = terminal.index;
        pong[2] = terminal.pos < terminal.len ? terminal.line[terminal.pos] : 0;
        pong[3] = terminal.pos+1 < terminal.len ? terminal.line[terminal.pos+1] : 0;
        terminal.in_flight = true;
    } else {
        pong[1] = ZC_SERIAL_ACK;
        zc_put16(pong+2, terminal.received);
    }
    return true;
}

void zc_serial_output(uint8_t id, const uint8_t r[ZC_SERIAL_RECORD])
{
    unsigned key = irq_lock();
    if (terminal.online && attached_tracker == id && terminal.session == r[0] && r[3] <= ZC_SERIAL_BYTES) {
        /* Preserve data beyond a hole while the tracker retries from the
         * cumulative ACK. Partial records may overlap either edge. Keep the
         * radio callback bounded to ten bytes, even when a large gap closes. */
        uint16_t start = zc_le16(r+1);
        for (unsigned i = 0; i < r[3]; ++i) {
            uint16_t offset = start + i;
            if ((uint16_t)(offset - terminal.received) >= REPLY_WINDOW) continue;
            unsigned pos = offset % REPLY_WINDOW;
            terminal.reply[pos] = r[4+i];
            terminal.present[pos / 8] |= 1u << (pos % 8);
        }
    }
    irq_unlock(key);
}
