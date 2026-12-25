/*
 * BL702 tracker <-> receiver radio format, version 2. Shared by both roles and
 * the RAM updater; byte offsets only, no struct casts.
 *
 * Envelope (before the hardware FCS):
 *   [0x01, 0x10, flags, prefix, base0..3]           flags = 2<<4 | reply<<3 | want_reply<<2 | pid
 *   request/reply on pipe 1..7: + [tracker_id, exchange_lo, exchange_hi]
 *   request/reply on pipe 0 (discovery): + [255, exchange_lo, exchange_hi, chip0..5]
 * then the body (at most ZC_BODY_MAX bytes). A reply echoes the request
 * envelope with want_reply cleared and reply set; it may be empty.
 *
 * OTA, the radio leg behind the upstream esb_ota.py HID protocol (receiver
 * esb_ota.c). Status bytes are the upstream OTA_STATUS_* codes below.
 *   receiver -> tracker, as the reply to the tracker's PING:
 *     QUERY    [B5, id, 2]                                            3 B
 *     BEGIN    [B0, id, 2, session(4), size(4), crc32(4), board(48)]   63 B
 *     ABORT    [B4, id, 2, session(4), 0]                              8 B
 *   tracker app -> receiver, in its own TDMA slot without ACK:
 *     INFO     [B6, id, chunk 0..5, 13 bytes of the upstream FW_INFO]  16 B
 *     STATUS   [B2, id, 2, session(4), status, next_seq(2), detail]    11 B
 *   RAM worker -> receiver: STATUS, as a request while RECEIVING or VERIFY_OK.
 *   Receiver reply (or an empty reply):
 *     CHUNK    [B1, id, seq(2), data(<= 60), crc32 of the preceding bytes(4)]
 *     ACTIVATE [B3, id, 2, session(4)]                                 7 B
 *     ABORT    as above
 * DATA packet seq carries image bytes [seq*60, seq*60+60), as esb_ota.py sends them.
 */
#ifndef ZC_WIRE_H
#define ZC_WIRE_H
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define ZC_WIRE_VERSION 2
#define ZC_BODY_MAX 72
#define ZC_BEGIN    0xB0
#define ZC_CHUNK    0xB1
#define ZC_STATUS   0xB2
#define ZC_ACTIVATE 0xB3
#define ZC_ABORT    0xB4
#define ZC_QUERY    0xB5
#define ZC_INFO     0xB6
#define ZC_BEGIN_LEN 63
#define ZC_OTA_DATA 60      /* image bytes per esb_ota.py DATA packet */
#define ZC_BOARD_MAX 48
/* Upstream OTA status codes (esb_ota.py STATUS_NAMES). */
#define ZC_OTA_READY          0x01
#define ZC_OTA_RECEIVING      0x02
#define ZC_OTA_VERIFY_OK      0x03
#define ZC_OTA_VERIFY_FAIL    0x04
#define ZC_OTA_COMPLETE       0x06
#define ZC_OTA_ERROR          0x10
#define ZC_OTA_BOARD_MISMATCH 0x11
#define ZC_OTA_FLASH_ERROR    0x12
#define ZC_OTA_SIZE_ERROR     0x13
#define ZC_OTA_TIMEOUT        0x15
/* Narrowest TDMA slot either role uses (610 us): 2-tick target offset (61 us)
 * + 100 us from target to radio trigger + the 432 us minimum frame. 18 ticks
 * (549 us) left 20 us for the trigger, which takes 20..60 us, so a full-rate
 * layout delivered almost nothing. */
#define ZC_MIN_SLOT_TICKS 20
#define ZC_HDR 8u
#define ZC_REQUEST 4u
#define ZC_REPLY 8u
#define ZC_PAIR_ID 255u
#define ZC_SLOT_BYTES 0x58000u
#define ZC_OTA_PACKETS_MAX ((ZC_SLOT_BYTES + ZC_OTA_DATA - 1) / ZC_OTA_DATA)

static inline uint16_t zc_le16(const uint8_t *p)
{ return p[0] | (uint16_t)p[1] << 8; }
static inline uint32_t zc_le32(const uint8_t *p)
{ return zc_le16(p) | (uint32_t)zc_le16(p+2) << 16; }
static inline void zc_put16(uint8_t *p, uint16_t n)
{ p[0] = n; p[1] = n >> 8; }
static inline void zc_put32(uint8_t *p, uint32_t n)
{ zc_put16(p,n); zc_put16(p+2,n>>16); }
static inline unsigned zc_head_len(unsigned pipe, unsigned flags)
{ return !(flags & (ZC_REPLY|ZC_REQUEST)) ? ZC_HDR : pipe ? 11u : 17u; }

/* n excludes hardware FCS. Validate before looking at any body field. */
static inline bool zc_frame_ok(const uint8_t *f, unsigned n, unsigned pipe)
{
    if (pipe > 7 || n < ZC_HDR || f[0] != 1 || f[1] != 0x10 || f[2] >> 4 != ZC_WIRE_VERSION)
        return false;
    unsigned flags = f[2] & 12, h = zc_head_len(pipe, flags);
    if (flags == 12 || n < h || n-h > ZC_BODY_MAX || (n == h && flags != ZC_REPLY)) return false;
    if (!flags) return true;
    return pipe ? f[8] < 16 && pipe == 1u + f[8]%7u : f[8] == ZC_PAIR_ID;
}
static inline bool zc_matching_reply(const uint8_t *request, const uint8_t *reply, unsigned h)
{
    if ((request[2] ^ reply[2]) != (ZC_REQUEST|ZC_REPLY)) return false;
    for (unsigned i = 3; i < h; ++i) if (request[i] != reply[i]) return false;
    return true;
}
/* Validate reply class as well as its routing tuple. In particular the chip
 * bytes in a discovery reply identify the requester, not the responder. */
static inline bool zc_reply_ok(const uint8_t *q, unsigned qn, const uint8_t *r, unsigned rn, unsigned pipe)
{
    if (!zc_frame_ok(r,rn,pipe) || !(r[2]&ZC_REPLY)) return false;
    unsigned h=zc_head_len(pipe,r[2]);
    if (qn<=h || !zc_matching_reply(q,r,h)) return false;
    const uint8_t *a=r+h, *b=q+h;
    unsigned n=rn-h;
    if (!n) return true;
    if (!pipe) return qn==h+8 && b[1]==1 && n==8 && a[0]==b[0] && a[1]<16;
    if (b[0]==0xf0 && qn==h+13) { /* PING: PONG, or an OTA control body */
        if (n<2 || a[1]!=q[8]) return false;
        if (a[0]==0xf1) return n==13 && a[2]==b[2];
        if (n<3 || a[2]!=ZC_WIRE_VERSION) return false;
        if (a[0]==ZC_QUERY) return n==3;
        return ((a[0]==ZC_BEGIN && n==ZC_BEGIN_LEN) || (a[0]==ZC_ABORT && n==8)) && zc_le32(a+3)!=0;
    }
    return (b[0]==0x10 || b[0]==0x13) && a[0]==0xaa && n>=2 && n==2u+2u*a[1];
}
static inline bool zc_ota_status_known(uint8_t s)
{
    return (s >= ZC_OTA_READY && s <= ZC_OTA_VERIFY_FAIL) || s == ZC_OTA_COMPLETE ||
           (s >= ZC_OTA_ERROR && s <= ZC_OTA_TIMEOUT && s != 0x14);
}
/* Worker pulls (requests) carry RECEIVING or VERIFY_OK; everything else is sent without ACK. */
static inline bool zc_ota_status_pulls(uint8_t s)
{
    return s == ZC_OTA_RECEIVING || s == ZC_OTA_VERIFY_OK;
}
static inline bool zc_status_ok(const uint8_t *b, unsigned n)
{
    return n == 11 && b[0] == ZC_STATUS && b[1] < 16 && b[2] == ZC_WIRE_VERSION &&
           zc_le32(b+3) && zc_ota_status_known(b[7]) && zc_le16(b+8) <= ZC_OTA_PACKETS_MAX;
}
#endif
