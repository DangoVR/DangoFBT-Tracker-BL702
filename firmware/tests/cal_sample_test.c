/* Exercise the real calibration publisher and consumer with an in-memory
 * message queue. A hook simulates preemption immediately before admission. */
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define CONFIG_SENSOR_USE_ACCEL_CALIBRATION 1
#define LOG_MODULE_REGISTER(...)
#define LOG_ERR(...)
#define LOG_INF(...)
#define __noinit
#define __aligned(n) _Alignas(n)
#define K_NO_WAIT 0
#define K_MSEC(ms) (ms)
#define k_msleep(ms) ((void)0)
#define watchdog_feed(channel) ((void)0)
#define v_epsilon(a,b,epsilon) false
typedef int k_timeout_t;
typedef long atomic_t;
typedef long atomic_val_t;
static long atomic_get(const long *p) { return *p; }
static void atomic_set(long *p, long v) { *p = v; }
static uint32_t k_uptime_get_32(void) { return 1234; }

struct k_spinlock { bool held; };
typedef int k_spinlock_key_t;
static void (*before_lock)(void);
static k_spinlock_key_t k_spin_lock(struct k_spinlock *lock)
{
	if (before_lock) {
		void (*run)(void) = before_lock;
		before_lock = NULL;
		run();
	}
	assert(!lock->held);
	lock->held = true;
	return 1;
}
static void k_spin_unlock(struct k_spinlock *lock, k_spinlock_key_t key)
{
	assert(lock->held && key);
	lock->held = false;
}

struct k_msgq {
	char *data;
	unsigned size, capacity, start, count;
};
#define STRUCT_SECTION_ITERABLE(type, name) struct type name
#define Z_MSGQ_INITIALIZER(name, buf, size, count) {buf, size, count, 0, 0}
static void k_msgq_purge(struct k_msgq *q) { q->start = q->count = 0; }
static int k_msgq_put(struct k_msgq *q, const void *src, int timeout)
{
	assert(!timeout);
	if (q->count == q->capacity) return -ENOMSG;
	unsigned pos = (q->start + q->count++) % q->capacity;
	memcpy(q->data + pos*q->size, src, q->size);
	return 0;
}
static int k_msgq_get(struct k_msgq *q, void *dst, int timeout)
{
	assert(!timeout);
	if (!q->count) return -ENOMSG;
	memcpy(dst, q->data + q->start*q->size, q->size);
	q->start = (q->start + 1) % q->capacity;
	q->count--;
	return 0;
}

#include "../fork/tracker/src/sensor/calibration/cal_sample.c"

static void begin_imu(void)
{
	sensor_calibration_samples_begin(CAL_SAMPLE_ACCEL | CAL_SAMPLE_GYRO);
}

int main(void)
{
	float v[3] = {0, 5, -1}, out[3];
	struct sensor_gyro_sample sample;
	assert(!sensor_peek_accel(out));
	sensor_sample_accel(v);
	assert(sensor_peek_accel(out) && out[1] == 5);
	assert(sensor_wait_accel(out, K_NO_WAIT) != 0);

	begin_imu();
	for (int i = 0; i < 70; ++i) {
		v[0] = i;
		sensor_sample_accel(v);
		sensor_sample_gyro(v, .005f);
	}
	for (int i = 6; i < 70; ++i) {
		assert(!sensor_wait_accel(out, K_NO_WAIT) && out[0] == i);
		assert(!sensor_wait_gyro(&sample, K_NO_WAIT) && sample.v[0] == i);
		assert(sample.dt == .005f && sample.sequence == i+1);
	}
	assert(sensor_wait_accel(out, K_NO_WAIT) != 0);
	before_lock = begin_imu;
	sensor_sample_accel(v);
	assert(sensor_wait_accel(out, K_NO_WAIT) != 0);
	before_lock = begin_imu;
	sensor_sample_gyro(v, .005f);
	sensor_sample_gyro(v, 0);
	assert(!sensor_wait_gyro(&sample, K_NO_WAIT) && !sample.dt && sample.sequence == 1);
	sensor_sample_accel(v);
#if CONFIG_SENSOR_USE_MAGNETOMETER
	const float field[3] = {1, 2, 3};
	sensor_calibration_samples_begin(CAL_SAMPLE_MAG);
	assert(sensor_wait_mag(out, K_NO_WAIT) != 0);
	sensor_sample_mag(field);
	sensor_sample_accel(v);
	assert(sensor_peek_accel(out) && out[0] == v[0]);
	assert(sensor_wait_accel(out, K_NO_WAIT) != 0);
	sensor_discard_pending_accel();
	assert(!sensor_wait_mag(out, K_NO_WAIT) && !memcmp(out, field, sizeof(out)));
	before_lock = begin_imu;
	sensor_sample_mag(field);
	assert(sensor_wait_accel(out, K_NO_WAIT) != 0);
	sensor_calibration_samples_begin(CAL_SAMPLE_MAG | CAL_SAMPLE_ACCEL);
	sensor_sample_mag(field);
	sensor_sample_accel(v);
	assert(sensor_wait_accel(out, K_NO_WAIT) != 0 && sensor_wait_mag(out, K_NO_WAIT) != 0);
#endif
	begin_imu();
	sensor_sample_accel(v);
	v[0] = -42;
	sensor_sample_accel(v);
	struct sensor_accel_observation obs;
	assert(!sensor_wait_accel_observation(&obs, K_NO_WAIT));
	assert(obs.v[0] == -42 && obs.observed_ms == 1234 && obs.sequence > 70);
	assert(sensor_wait_accel(out, K_NO_WAIT) != 0);
	sensor_sample_accel(v);
	sensor_calibration_samples_end();
	begin_imu();
	assert(sensor_wait_accel(out, K_NO_WAIT) != 0);
	return 0;
}
