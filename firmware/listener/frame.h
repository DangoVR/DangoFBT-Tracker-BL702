/* Metadata for the P1 bench listener. Keep payloads off the USB interface. */
#pragma once
#include <string.h>
#include "zc_wire.h"
#include "zc_serial.h"
#include "tracker_event_protocol.h"

struct observation {
    uint32_t us, number;
    uint8_t id, type, seq, bytes, motion;
    int8_t rssi;
};

/* Same sub-record lengths as receiver esb_receive_composite(). */
static inline bool listener_composite(const uint8_t *p, unsigned n, uint8_t *motion)
{
    static const uint8_t sizes[] = {13, 14, 13, 2, 14, 8};
    if (n < 5 || !p[2]) return false;
    unsigned pos = 3, end = n - 1;
    for (unsigned i = 0; i < p[2]; ++i) {
        if (pos >= end) return false;
        unsigned type = p[pos++];
        if (type < sizeof(sizes)) {
            pos += sizes[type];
            if (type == 1 || type == 2 || type == 4) ++*motion;
        } else if (type == ZC_SERIAL_DATA) {
            pos += ZC_SERIAL_RECORD;
        } else if (type == TRACKER_EVENT_ESB_TYPE) {
            /* Event-only retries do not participate in the pose sequence. */
            struct tracker_event event;
            if (!i || i + 1 != p[2] || !tracker_event_decode_body(p[1], p + pos, end - pos, &event))
                return false;
            pos += TRACKER_EVENT_BODY_LEN;
        } else {
            return false;
        }
    }
    return pos == end;
}

/* Match esb_set_addr_unified for C000-prefixed receivers. The offset
 * byte is zero. The low four bytes form the little-endian data base. */
#define NET_BYTE(n) ((LISTENER_NETWORK >> (8u * (n))) & 0xffu)
#define BASE_BYTE(n) ((NET_BYTE(n) == 0 || NET_BYTE(n) == 0x55 || NET_BYTE(n) == 0xaa) \
                      ? NET_BYTE(n) + 8 : NET_BYTE(n))

/* CRC checked by LMAC. n excludes the hardware FCS. */
static inline bool listener_parse(const uint8_t *f, unsigned n, struct observation *o)
{
    static const uint8_t base[] = {BASE_BYTE(0), BASE_BYTE(1), BASE_BYTE(2), BASE_BYTE(3)};
    if (n < ZC_HDR || memcmp(f + 4, base, 4) || f[3] < 0xc1 || f[3] > 0xc7)
        return false;
    unsigned pipe = f[3] - 0xc0;
    if (!zc_frame_ok(f, n, pipe)) return false;
    unsigned flags = f[2] & (ZC_REQUEST | ZC_REPLY);
    unsigned h = zc_head_len(pipe, flags);
    const uint8_t *p = f + h;
    n -= h;
    if (n < 2 || p[1] >= 16 || pipe != 1u + p[1] % 7u) return false;
    o->motion = 0;
    if (flags) {
        if (n != 13 || f[8] != p[1] || p[0] != (flags == ZC_REQUEST ? 0xf0 : 0xf1))
            return false;
        o->seq = p[2]; /* PING counter, echoed by PONG */
    } else {
        if (p[0] == 0xfe) {
            if (!listener_composite(p, n, &o->motion)) return false;
        } else {
            if (n != 17 || p[0] > 7) return false;
            o->motion = p[0] == 1 || p[0] == 2 || p[0] == 4;
        }
        o->seq = p[n - 1];
    }
    o->id = p[1];
    o->type = p[0];
    o->bytes = n;
    return true;
}
