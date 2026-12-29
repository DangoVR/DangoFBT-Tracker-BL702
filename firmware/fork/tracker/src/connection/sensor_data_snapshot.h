#ifndef SLIMENRF_SENSOR_DATA_SNAPSHOT_H
#define SLIMENRF_SENSOR_DATA_SNAPSHOT_H

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#ifndef POSE_SLOT_HOST_TEST
#include <zephyr/sys/atomic.h>
#endif
#include "../util.h"

#include "zc_slot.h"
#include "zc_wire.h"

enum sensor_stream { SENSOR_STREAM_QA = 1, SENSOR_STREAM_M = 2 };
typedef struct {
	float q[4], a[3];
	uint32_t qa_generation;
#if CONFIG_SENSOR_USE_MAGNETOMETER
	float m[3];
	uint32_t m_generation;
#endif
#if ZC_PATH_DIAG
	uint32_t qa_us, m_us;
#endif
	volatile uint8_t pending;
	bool precise;
	volatile bool have_qa;
} sensor_data_capture_t;

/* Single sensor producer. Presence is separate from generation (zero is a
 * valid generation after wrap). Neither fresh mag nor QA implies the other. */
static inline bool pose_publish(sensor_data_capture_t *s, const float *q, const float *a,
                                bool precise, const float *m, uint32_t now_us)
{
	static const float zero[3] = {0};
	if (q && !v_finite(a, 3)) a = zero;
#if CONFIG_SENSOR_USE_MAGNETOMETER
	if (m && !v_finite(m, 3)) m = NULL;
#endif
	if (!q && !m) return false;
	unsigned long irq = zc_atomic_lock();
	uint8_t previous = s->pending, bits = previous;
	if (q) {
		for (int i = 0; i < 4; ++i) s->q[i] = q[i];
		for (int i = 0; i < 3; ++i) s->a[i] = a[i];
		s->qa_generation++;
		s->precise = precise;
		s->have_qa = true;
		bits |= SENSOR_STREAM_QA;
#if ZC_PATH_DIAG
		s->qa_us = now_us;
#endif
	}
#if CONFIG_SENSOR_USE_MAGNETOMETER
	if (m) {
		for (int i = 0; i < 3; ++i) s->m[i] = m[i];
		s->m_generation++;
		bits |= SENSOR_STREAM_M;
#if ZC_PATH_DIAG
		s->m_us = now_us;
#endif
	}
#endif
	s->pending = bits;
	zc_atomic_unlock(irq);
	return bits != previous;
}

static inline int pose_wait_capture(const struct zc_tx_plan *p, const sensor_data_capture_t *s,
                                    sensor_data_capture_t *out)
{
	int err = zc_slot_wait(p);
	if (err || !out) return err;
	unsigned long irq = zc_atomic_lock();
	*out = *s;
	zc_atomic_unlock(irq);
	return 0;
}

static inline void pose_commit(sensor_data_capture_t *s, const sensor_data_capture_t *sent, uint8_t streams)
{
	unsigned long irq = zc_atomic_lock();
	if (sent->qa_generation == s->qa_generation)
		s->pending &= ~(streams & SENSOR_STREAM_QA);
#if (defined(CONFIG_SENSOR_USE_MAGNETOMETER) && CONFIG_SENSOR_USE_MAGNETOMETER)
	if (sent->m_generation == s->m_generation)
		s->pending &= ~(streams & SENSOR_STREAM_M);
#endif
	zc_atomic_unlock(irq);
}

static inline int pose_submit_frame(const struct zc_tx_plan *p, const uint8_t *bytes, uint8_t n,
                                    sensor_data_capture_t *s, const sensor_data_capture_t *sent, uint8_t streams)
{
	int err = zc_tx_submit(p, bytes, n);
	if (!err && streams) pose_commit(s, sent, streams);
	return err;
}

/* One connection-thread owner. Only accepted INFO records consume the burst;
 * a compact pose carries a battery reading but not the board and sensor IDs. */
#define INFO_BURST_COUNT 5
struct info_schedule {
	uint32_t last_ms;
	uint8_t burst;
};

static inline uint32_t info_delay(const struct info_schedule *s, uint32_t now)
{
	uint32_t interval = s->burst ? 150 : 1000;
	uint32_t elapsed = now - s->last_ms;
	return elapsed >= interval ? 0 : interval - elapsed;
}

static inline void info_sent(struct info_schedule *s, uint32_t now)
{
	s->last_ms = now;
	if (s->burst) s->burst--;
}

/* Build in composite layout. A single record can also use the 17-byte
 * normal form, even if its equivalent composite would exceed the cap. */
struct pose_frame {
	uint8_t data[ZC_BODY_MAX], used, count, cap;
};
static inline uint8_t *pose_append(struct pose_frame *f, uint8_t type, uint8_t n)
{
	unsigned end = f->used + 1u + n;
	if (end + 1 > f->cap && (f->count || f->cap < 17 || n > 14)) return NULL;
	f->data[f->used] = type;
	uint8_t *dst = f->data + f->used + 1;
	f->used = end;
	f->count++;
	return dst;
}
static inline uint8_t pose_finish(struct pose_frame *f, uint8_t id, uint8_t sequence, uint8_t **body)
{
	if (!f->count) return 0;
	uint8_t *buf = f->data;
	uint8_t pos = f->used;
	if (f->count == 1 && f->cap >= 17 && pos <= 18) {
		/* The first payload already starts at +4. Use +2 as the start of
		 * its normal header rather than moving the payload on every pose. */
		buf += 2;
		buf[0] = buf[1];
		pos -= 2;
		while (pos < 16) buf[pos++] = 0;
	} else {
		buf[0] = 0xfe;
		buf[2] = f->count;
	}
	buf[1] = id;
	buf[pos++] = sequence;
	*body = buf;
	return pos;
}

static inline void pose_le16(uint8_t *p, int16_t value)
{
	p[0] = (uint8_t)value;
	p[1] = (uint16_t)value >> 8;
}
static inline void pose_encode_qa(uint8_t *p, const sensor_data_capture_t *s)
{
	for (unsigned i = 0; i < 4; ++i) pose_le16(p + 2*i, TO_FIXED_15(s->q[(i+1)%4]));
	for (unsigned i = 0; i < 3; ++i) pose_le16(p + 8 + 2*i, TO_FIXED_7(s->a[i]));
}
/* q_fem supplies v. These bytes follow the three battery/temp bytes. */
static inline void pose_encode_compact(uint8_t *p, const float v[3], const float a[3])
{
	uint32_t x = SATURATE_UINT10(1024 * ((v[0] + 1) / 2));
	uint32_t y = SATURATE_UINT11(2048 * ((v[1] + 1) / 2));
	uint32_t z = SATURATE_UINT11(2048 * ((v[2] + 1) / 2));
	uint32_t packed = x | (y << 10) | (z << 21);
	pose_le16(p, packed);
	pose_le16(p + 2, packed >> 16);
	for (unsigned i = 0; i < 3; ++i) pose_le16(p + 4 + 2*i, TO_FIXED_7(a[i]));
}
#endif
