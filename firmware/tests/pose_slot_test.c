#include <assert.h>
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define POSE_SLOT_HOST_TEST 1
#define CONFIG_SENSOR_USE_MAGNETOMETER 1
#include "../fork/tracker/src/connection/connection.h"
#include "zc_slot.h"
#include "../fork/tracker/src/system/test_mode.h"
static unsigned locked;
static unsigned long zc_atomic_lock(void) { assert(!locked); return ++locked; }
static void zc_atomic_unlock(unsigned long k) { assert(locked && k == 1); locked = 0; }
#include "../fork/tracker/src/connection/sensor_data_snapshot.h"

static sensor_data_capture_t latest;
static int wait_err, kick_err;
static void (*at_cutoff)(void), (*at_kick)(void);
int zc_slot_wait(const struct zc_tx_plan *p)
{
	assert(!locked && p->cap);
	if (at_cutoff) at_cutoff();
	return wait_err;
}
int zc_tx_submit(const struct zc_tx_plan *p, const uint8_t *buf, uint8_t n)
{
	assert(!locked && buf && n > 0 && n <= p->cap);
	if (at_kick) at_kick();
	return kick_err;
}
static const float qa[4] = {.5f, -.5f, .5f, -.5f}, acc[3] = {1, -2, .5f}, mag[3] = {4, 5, 6};
static const float identity[4] = {1, 0, 0, 0}, zero[3] = {0};
static void new_qa(void) { assert(!pose_publish(&latest, qa, acc, true, NULL, 1)); }
static void new_mag(void) { assert(!pose_publish(&latest, NULL, NULL, false, mag, 2)); }
static void check_slot(void)
{
	struct zc_tx_plan p = {.cap = 17};
	sensor_data_capture_t s = {0};
	latest.qa_generation = UINT32_MAX - 1;
	latest.m_generation = UINT32_MAX;
	assert(pose_publish(&latest, identity, zero, false, zero, 0));
	assert(latest.have_qa && latest.pending == 3 && !latest.m_generation);
	/* A control wake just before the wait must not capture or clear work. */
	wait_err = -EAGAIN;
	assert(pose_wait_capture(&p, &latest, &s) == -EAGAIN && !s.have_qa);
	assert(latest.pending == 3);
	wait_err = 0;
	at_cutoff = new_qa;
	assert(!pose_wait_capture(&p, &latest, &s));
	assert(s.have_qa && !s.qa_generation && s.precise);
	assert(!memcmp(qa, s.q, sizeof(qa)) && !memcmp(acc, s.a, sizeof(acc)));
	at_cutoff = NULL;
	struct pose_frame f = {.used=3, .cap=p.cap};
	pose_encode_qa(pose_append(&f, 1, 14), &s);
	assert(!pose_append(&f, 4, 14));
	uint8_t *body;
	uint8_t n = pose_finish(&f, 3, 0x21, &body);
	const uint8_t golden[] = {1,3,0,0xc0,0,0x40,0,0xc0,0,0x40,0x80,0,0,0xff,0x40,0,0x21};
	assert(n == sizeof(golden) && !memcmp(body, golden, n));
	kick_err = -EBUSY;
	assert(pose_submit_frame(&p, body, n, &latest, &s, 1) == -EBUSY && latest.pending == 3);
	kick_err = 0;
	at_kick = new_qa;
	assert(!pose_submit_frame(&p, body, n, &latest, &s, 1));
	assert(latest.pending == 3 && latest.qa_generation == 1);
	assert(!pose_wait_capture(&p, &latest, &s));
	at_kick = new_mag;
	assert(!pose_submit_frame(&p, body, n, &latest, &s, 1));
	assert(latest.pending == SENSOR_STREAM_M);
	assert(!pose_wait_capture(&p, &latest, &s));
	assert(!memcmp(s.m, mag, sizeof(mag)) && s.m_generation == 1);
	pose_commit(&latest, &s, SENSOR_STREAM_M);
	assert(!latest.pending);
	/* A test repeat retains complete bytes after both dirty bits clear. */
	assert(!pose_wait_capture(&p, &latest, &s));
	assert(s.have_qa && !s.pending && !memcmp(s.q, qa, sizeof(qa)));
	/* A mag-only completion must not consume a simultaneous new QA. */
	assert(pose_publish(&latest, identity, zero, false, mag, 3));
	assert(!pose_wait_capture(&p, &latest, &s));
	new_mag();
	pose_commit(&latest, &s, SENSOR_STREAM_M);
	assert(latest.pending == 3);
}

static void check_caps(void)
{
	/* A short composite fits a status where the padded normal form won't. */
	for (unsigned cap = 1; cap <= ZC_BODY_MAX; ++cap) {
		struct pose_frame f = {.used=3, .cap=cap};
		uint8_t *dst = pose_append(&f, 1, 14);
		assert(!!dst == (cap >= 17));
		if (dst) memset(dst, 0xaa, 14);
		dst = pose_append(&f, 3, 2);
		assert(!!dst == ((cap >= 7 && cap < 17) || cap >= 22));
		if (dst) { dst[0] = 1; dst[1] = 2; }
		uint8_t *body = NULL;
		uint8_t n = pose_finish(&f, 4, 9, &body);
		assert(n <= cap);
		if (cap < 7) assert(!n);
		else if (cap < 17) {
			const uint8_t short_status[] = {0xfe,4,1,3,1,2,9};
			assert(n == 7 && !memcmp(body, short_status, 7));
		} else if (cap < 22) assert(n == 17 && body[0] == 1 && body[16] == 9);
		else assert(n == 22 && body[0] == 0xfe && body[2] == 2 && body[18] == 3 && body[21] == 9);
	}
	struct pose_frame f = {.used=3, .cap=72};
	uint8_t *compact = pose_append(&f, 2, 13);
	memcpy(compact, "abc", 3);
	pose_encode_compact(compact + 3, zero, acc); /* identity q_fem vector */
	uint8_t *event = pose_append(&f, 0xe0, 15);
	for (unsigned i = 0; i < 15; ++i) event[i] = i;
	const uint8_t golden[] = {0xfe,2,2,2,'a','b','c',0,2,0x10,0x80,0x80,0,0,0xff,0x40,0,
		0xe0,0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,255};
	uint8_t *body;
	assert(pose_finish(&f, 2, 255, &body) == sizeof(golden));
	assert(!memcmp(body, golden, sizeof(golden)));
}
static void check_motion_gate(void)
{
	assert(pose_update_kind(identity, identity, false, 499, NORMAL_POSE_HEARTBEAT_MS) == POSE_IDLE);
	assert(pose_update_kind(identity, identity, false, 6, 0) == POSE_HEARTBEAT);
	assert(pose_update_kind(identity, identity, false, 500, NORMAL_POSE_HEARTBEAT_MS) == POSE_HEARTBEAT);
	assert(pose_update_kind(identity, identity, true, 0, 1000) == POSE_MOTION);
	for (unsigned i = 0; i < 2; ++i) {
		float threshold = i ? POSE_PRECISE_DOT : POSE_MOTION_DOT;
		float eps = i ? .005f : .001f;
		float dot = 1.0f;
		for (unsigned j = 0; j < 256; ++j, dot = nextafterf(dot, 0)) {
			float q[4] = {-dot,0,0,0};
			assert(pose_near(q, identity, threshold) == (2*acosf(dot) < eps));
		}
	}
}
static void check_info_schedule(void)
{
	struct info_schedule s = {.last_ms = UINT32_MAX - 70, .burst = INFO_BURST_COUNT};
	for (unsigned i = 0; i < 5; ++i) {
		assert(info_delay(&s, s.last_ms + 149) == 1);
		assert(!info_delay(&s, s.last_ms + 150));
		assert(!info_delay(&s, s.last_ms + 160));
		info_sent(&s, s.last_ms + 160);
	}
	for (unsigned i = 0; i < 20; ++i) {
		assert(info_delay(&s, s.last_ms + 999) == 1);
		assert(!info_delay(&s, s.last_ms + 1000));
		info_sent(&s, s.last_ms + 1000);
	}
	s.burst = INFO_BURST_COUNT;
	assert(!info_delay(&s, s.last_ms + 250));
}

static void check_invalid_vectors(void)
{
	sensor_data_capture_t s = {0};
	const float bad[] = {NAN, 0, INFINITY};
	assert(!pose_publish(&s, NULL, NULL, false, bad, 0));
	assert(!s.m_generation && !s.pending);
	assert(pose_publish(&s, qa, bad, false, mag, 1));
	assert(!memcmp(s.a, zero, sizeof(zero)) && !memcmp(s.m, mag, sizeof(mag)));
	assert(!pose_publish(&s, qa, acc, true, bad, 2));
	assert(s.m_generation == 1 && s.qa_generation == 2);
	assert(!memcmp(s.a, acc, sizeof(acc)) && !memcmp(s.m, mag, sizeof(mag)));
}

int main(void)
{
	check_invalid_vectors();
	check_info_schedule();
	check_motion_gate();
	check_slot();
	check_caps();
	puts("pose slot tests passed");
}
