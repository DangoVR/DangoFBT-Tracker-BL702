/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2025 SlimeVR Contributors

	Permission is hereby granted, free of charge, to any person obtaining a copy
	of this software and associated documentation files (the "Software"), to deal
	in the Software without restriction, including without limitation the rights
	to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
	copies of the Software, and to permit persons to whom the Software is
	furnished to do so, subject to the following conditions:

	The above copyright notice and this permission notice shall be included in
	all copies or substantial portions of the Software.

	THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
	IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
	FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
	AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
	LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
	OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
	THE SOFTWARE.
*/
/* Receiver half of the tracker OTA. The host talks upstream esb_ota.py; the
 * tracker answers QUERY with FW_INFO, accepts BEGIN, then hands over to its
 * RAM worker, which pulls the image packet by packet. During a session the
 * receiver serves only that tracker (solo filter in connection/esb.c).
 *
 *   host            receiver                          tracker
 *   QUERY_INFO  ->  QUERY in the next PONG slot   ->  app: 6 INFO chunks  -> FW_INFO x6
 *   BEGIN       ->  BEGIN in the next PONG slot   ->  app: STATUS READY   -> STATUS
 *                   (held up to 14 s while the tracker is not linked, e.g. relinking after
 *                   the previous tracker's session; then STATUS ERROR)
 *   DATA seq    ->  ring[seq % 128]               <-  worker pulls next_seq, gets CHUNK
 *   (STATUS RECEIVING, next_seq, at most every 30 ms)
 *   VERIFY      ->  latest worker result              worker checks CRC32 once all data is in
 *   ACTIVATE    ->  ACTIVATE reply to the next pull -> worker writes the boot header, COMPLETE
 */
#include "esb_ota.h"
#include "hid.h"
#include <esb.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>
#include <string.h>

#include "zc_wire.h"
#include "zc_slot.h"

enum { QUERY_INFO = 0xf0, FW_INFO, BEGIN, DATA, STATUS, VERIFY, ACTIVATE, ABORT };
#define RING 128          /* esb_ota.py keeps at most 112 packets in flight */
#define STALL_MS 30000    /* no tracker progress (worker idle timeout is 20 s) */
#define QUERY_MS 6000     /* esb_ota.py waits 6 s for FW_INFO */
/* A BEGIN for a tracker that is not linked yet is held this long, then refused. The other
 * trackers take about 10 s to relink after a session; SlimeNRF-Helper sends the next BEGIN
 * 2 s after one ends and waits 15 s, esb_ota.py waits 15 s from its first BEGIN. */
#define HOLD_MS 14000

/* Shared by the USB callback, the HID work queue, the RX task and the radio
 * callback; every access holds irq_lock. */
static struct {
	bool active, offered, activate, abort;
	uint8_t id, status;   /* status: latest upstream code from the tracker, 0 = none yet */
	uint16_t total, next; /* next: the tracker's next needed packet */
	uint32_t session, size, crc, head, changed_ms, forwarded_ms;
	uint8_t begin[ZC_BEGIN_LEN];
} ota = {.id = 0xff};
/* Only present while the dedicated update endpoint is selected. Parallel
 * arrays avoid two bytes of padding per entry. No allocation on the RF or
 * HID data path, even on the first packet. */
struct relay_window {
	uint8_t data[RING][ZC_OTA_DATA];
	uint32_t crc[RING];
	uint16_t seq[RING];
};
static struct relay_window *ring;
static uint8_t query_id = 0xff;
static uint32_t query_ms;
static struct { bool on; uint8_t p[ZC_BEGIN_LEN]; uint32_t ms; } held; /* host BEGIN bytes 0..62 */

/* USB mode changes are serialized by the Receiver console. Allocate before
 * disconnecting, so even an allocation failure leaves both ports available.
 * BEGIN and release use the same lock, including a held BEGIN awaiting relink. */
bool esb_ota_relay_enable(bool enable)
{
	if (enable == (ring != NULL)) return true;
	struct relay_window *next = enable ? k_malloc(sizeof(*next)) : NULL;
	if (enable && !next) return false;
	unsigned key = irq_lock();
	if (ota.active || held.on) {
		irq_unlock(key);
		if (next) k_free(next);
		return false;
	}
	struct relay_window *old = ring;
	ring = next;
	irq_unlock(key);
	if (old) k_free(old);
	return true;
}

/* HID STATUS as esb_ota.py parses it. Caller holds irq_lock. */
static void snapshot(uint8_t r[16])
{
	uint32_t bytes = MIN((uint32_t)ota.next * ZC_OTA_DATA, ota.size);
	uint32_t queued = ota.head > ota.next ? ota.head - ota.next : 0;
	memset(r, 0, 16);
	r[0] = STATUS;
	r[1] = ota.id;
	r[2] = ota.status;
	sys_put_be16(ota.next, r + 3);
	sys_put_le32(bytes, r + 5);
	r[9] = MIN(queued, 255);
	r[10] = 1; /* targets */
	ota.forwarded_ms = k_uptime_get_32();
}

static void finish(uint8_t status)
{
	ota.status = status;
	ota.active = ota.activate = ota.abort = false;
}

bool esb_ota_relay_is_active(void)
{
	unsigned int k = irq_lock();
	bool active = ota.active;
	irq_unlock(k);
	return active;
}

bool esb_ota_relay_is_target(uint8_t id)
{
	unsigned int k = irq_lock();
	bool target = ota.active && ota.id == id;
	irq_unlock(k);
	return target;
}

void esb_ota_forget_tracker(uint8_t id)
{
	uint8_t r[16] = {0};
	unsigned int k = irq_lock();
	if (query_id == id) query_id = 0xff;
	if (held.on && held.p[1] == id) {
		held.on = false;
		r[0] = STATUS;
		r[1] = id;
		r[2] = ZC_OTA_ERROR;
	}
	if (ota.active && ota.id == id) {
		finish(ZC_OTA_ERROR);
		snapshot(r);
	}
	irq_unlock(k);
	if (r[0]) hid_write_packet_n(r, 0);
}

static uint8_t begin(const uint8_t *p, uint8_t r[16]);

void esb_ota_relay_tick(void)
{
	uint8_t r[16] = {0};
	unsigned int k = irq_lock();
	uint32_t now = k_uptime_get_32();
	if (query_id != 0xff && now - query_ms >= QUERY_MS) query_id = 0xff;
	if (held.on && !ota.active && (zc_ota_ready(held.p[1]) || now - held.ms >= HOLD_MS)) {
		uint8_t refused = zc_ota_ready(held.p[1]) ? begin(held.p, r) : ZC_OTA_ERROR;
		held.on = false;
		if (refused) {
			r[0] = STATUS;
			r[1] = held.p[1];
			r[2] = refused;
		}
	}
	if (ota.active && now - ota.changed_ms >= STALL_MS) {
		finish(ZC_OTA_TIMEOUT);
		snapshot(r);
	}
	irq_unlock(k);
	if (r[0]) hid_write_packet_n(r, 0);
}

static void cancel(uint8_t id)
{
	if (id == 0xff || id == query_id) query_id = 0xff;
	if (id == 0xff || id == held.p[1]) held.on = false;
	if (!ota.active || (id != 0xff && id != ota.id)) return;
	if (ota.offered) ota.abort = true; /* delivered to the app or the worker */
	else finish(ZC_OTA_ERROR);
}

/* Returns a refusal code for the requesting id, or 0. Caller holds irq_lock. */
static uint8_t begin(const uint8_t *p, uint8_t r[16])
{
	uint8_t id = p[1];
	uint32_t size = sys_get_le32(p + 2), crc = sys_get_le32(p + 6);
	uint16_t total = sys_get_be16(p + 10), base = sys_get_be16(p + 61);
	if (!ring || p[12] != 1) return ZC_OTA_ERROR;
	if (size <= 0x1000 || size > ZC_SLOT_BYTES || total != (size + ZC_OTA_DATA - 1) / ZC_OTA_DATA ||
	    (base && base != 0x10000 >> 12)) return ZC_OTA_SIZE_ERROR;
	if (ota.active) {
		/* esb_ota.py repeats BEGIN every 3 s until READY. */
		if (ota.id != id || ota.size != size || ota.crc != crc || memcmp(ota.begin + 15, p + 13, ZC_BOARD_MAX - 1))
			return ZC_OTA_ERROR; /* one tracker at a time */
		if (ota.status) snapshot(r);
		return 0;
	}
	if (held.on && held.p[1] != id) return ZC_OTA_ERROR; /* one tracker at a time */
	if (!zc_ota_ready(id)) {
		if (!held.on) {
			held.on = true;
			held.ms = k_uptime_get_32();
			memcpy(held.p, p, ZC_BEGIN_LEN);
			return 0;
		}
		/* A repeat keeps the first deadline; a different BEGIN for the same tracker is refused. */
		return memcmp(held.p, p, ZC_BEGIN_LEN) ? ZC_OTA_ERROR : 0;
	}
	held.on = false;
	uint32_t now = k_uptime_get_32();
	ota.active = true;
	ota.offered = ota.activate = ota.abort = false;
	ota.id = id;
	ota.status = 0;
	ota.size = size;
	ota.crc = crc;
	ota.total = total;
	ota.next = 0;
	ota.head = 0;
	ota.session = now | 0x80000000u; /* never zero; fences frames of earlier sessions */
	ota.changed_ms = now;
	memset(ota.begin, 0, sizeof(ota.begin));
	ota.begin[0] = ZC_BEGIN;
	ota.begin[1] = id;
	ota.begin[2] = ZC_WIRE_VERSION;
	sys_put_le32(ota.session, ota.begin + 3);
	sys_put_le32(size, ota.begin + 7);
	sys_put_le32(crc, ota.begin + 11);
	memcpy(ota.begin + 15, p + 13, ZC_BOARD_MAX - 1);
	for (unsigned i = 0; i < RING; ++i) ring->seq[i] = UINT16_MAX;
	query_id = 0xff;
	return 0;
}

void esb_ota_relay_process_hid(const uint8_t *p, size_t len)
{
	if (len != 64) return;
	uint8_t r[16] = {0}, refused = 0, id = p[1];
	unsigned int k = irq_lock();
	switch (p[0]) {
	case QUERY_INFO:
		if (id < 16 && !ota.active) {
			query_id = id;
			query_ms = k_uptime_get_32();
		}
		break;
	case BEGIN:
		if (id < 16) refused = begin(p, r);
		break;
	case DATA: {
		/* No HID output on this path: it may run in the USB callback. */
		uint16_t seq = sys_get_be16(p + 2);
		if (!ota.active || seq >= ota.total || seq < ota.next || seq - ota.next >= RING) break;
		unsigned n = MIN(ZC_OTA_DATA, ota.size - (uint32_t)seq * ZC_OTA_DATA);
		uint8_t hdr[4] = {ZC_CHUNK, ota.id, seq, seq >> 8};
		ring->seq[seq % RING] = seq;
		memcpy(ring->data[seq % RING], p + 4, n);
		ring->crc[seq % RING] = crc32_ieee_update(crc32_ieee(hdr, sizeof(hdr)), p + 4, n);
		if (seq + 1u > ota.head) ota.head = seq + 1u;
		break;
	}
	case VERIFY:
	case ACTIVATE:
		if (id != ota.id || !ota.status) break;
		if (p[0] == ACTIVATE && ota.active && ota.status == ZC_OTA_VERIFY_OK) ota.activate = true;
		else if (ota.status != ZC_OTA_READY && ota.status != ZC_OTA_RECEIVING) snapshot(r); /* repeat the result */
		break;
	case ABORT:
		cancel(id);
		break;
	}
	irq_unlock(k);
	if (refused) {
		r[0] = STATUS;
		r[1] = id;
		r[2] = refused;
	}
	if (r[0]) hid_write_packet_n(r, 0);
}

void esb_ota_relay_fill_ack(uint8_t id, uint32_t pipe, struct esb_payload *ack, bool *has_ack,
                            const uint8_t *rx, uint8_t len)
{
	uint8_t body[ZC_BODY_MAX], n = 0;
	*has_ack = false;
	unsigned int k = irq_lock();
	bool ours = ota.active && id == ota.id && pipe == 1u + id % 7u;
	if (ours && ota.abort) {
		memcpy(body, ota.begin, 7);
		body[0] = ZC_ABORT;
		body[7] = 0;
		n = 8;
	} else if (!rx) {
		if (ours && !ota.status) {
			memcpy(body, ota.begin, ZC_BEGIN_LEN);
			n = ZC_BEGIN_LEN;
			ota.offered = true;
		} else if (!ota.active && id == query_id && pipe == 1u + id % 7u) {
			body[0] = ZC_QUERY;
			body[1] = id;
			body[2] = ZC_WIRE_VERSION;
			n = 3;
			query_id = 0xff;
		}
	} else if (ours && len == 11 && rx[0] == ZC_STATUS && sys_get_le32(rx + 3) == ota.session) {
		uint16_t seq = sys_get_le16(rx + 8);
		if (rx[7] == ZC_OTA_VERIFY_OK && ota.activate) {
			memcpy(body, ota.begin, 7);
			body[0] = ZC_ACTIVATE;
			n = 7;
		} else if (rx[7] == ZC_OTA_RECEIVING && seq < ota.total && ring->seq[seq % RING] == seq) {
			unsigned m = MIN(ZC_OTA_DATA, ota.size - (uint32_t)seq * ZC_OTA_DATA);
			body[0] = ZC_CHUNK;
			body[1] = id;
			sys_put_le16(seq, body + 2);
			memcpy(body + 4, ring->data[seq % RING], m);
			sys_put_le32(ring->crc[seq % RING], body + 4 + m);
			n = 8 + m;
		}
	}
	if (n) {
		ack->pipe = pipe;
		ack->length = n;
		ack->noack = false;
		memcpy(ack->data, body, n);
		*has_ack = true;
	}
	irq_unlock(k);
}

void esb_ota_relay_process_tracker_packet(const uint8_t *p, size_t len)
{
	uint8_t r[16] = {0};
	if (len == 16 && p[0] == ZC_INFO && p[1] < 16 && p[2] < 6) {
		memcpy(r, p, 16);
		r[0] = FW_INFO;
		hid_write_packet_n(r, 0);
		return;
	}
	if (!zc_status_ok(p, len)) return;
	unsigned int k = irq_lock();
	if (ota.active && p[1] == ota.id && sys_get_le32(p + 3) == ota.session) {
		uint32_t now = k_uptime_get_32();
		uint16_t seq = sys_get_le16(p + 8);
		uint8_t s = p[7];
		bool changed = s != ota.status;
		if (seq > ota.next && seq <= ota.total) {
			ota.next = seq;
			ota.changed_ms = now;
		}
		if (changed) ota.changed_ms = now;
		ota.status = s;
		bool terminal = s != ZC_OTA_READY && !zc_ota_status_pulls(s);
		if (terminal) finish(s);
		if (changed || terminal || now - ota.forwarded_ms >= 30) snapshot(r);
		if (s == ZC_OTA_VERIFY_FAIL) {
			/* esb_ota.py is still in its transfer loop here and crashes on a terminal status for its only
			 * target. Report the data as consumed; VERIFY then repeats the VERIFY_FAIL result. */
			r[2] = ZC_OTA_RECEIVING;
			sys_put_be16(ota.total, r + 3);
		}
	}
	irq_unlock(k);
	if (r[0]) hid_write_packet_n(r, 0);
}

void esb_ota_relay_console_cmd(uint8_t id, const char *cmd)
{
	unsigned int k = irq_lock();
	if (!strcmp(cmd, "abort")) cancel(id);
	bool active = ota.active, waiting = held.on;
	uint8_t target = ota.id, status = ota.status, held_id = held.p[1];
	uint16_t next = ota.next, total = ota.total;
	uint32_t held_ms = k_uptime_get_32() - held.ms;
	irq_unlock(k);
	if (waiting) printk("OTA BEGIN for id %u held %u ms, waiting for its link\n", held_id, (unsigned)held_ms);
	if (target == 0xff) printk("OTA idle\n");
	else printk("OTA id %u %s status 0x%02x next %u/%u\n", target, active ? "active" : "ended", status, next, total);
}
