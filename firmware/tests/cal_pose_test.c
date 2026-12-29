/* Run the tracker pose collector and IMU persistence against a scripted sensor. */
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define CONFIG_SENSOR_USE_ACCEL_CALIBRATION 1
#define CONFIG_SENSOR_ACCEL_OVERSAMPLING 1
#define LOG_MODULE_REGISTER(...)
#define LOG_INF(...)
#define LOG_WRN(...)
#define LOG_ERR(...)
#define printk(...)
#define watchdog_feed(...)
#define watchdog_cal_wait()
#define wait_for_threads()
#define MAX(a,b) ((a) > (b) ? (a) : (b))
typedef int k_timeout_t;
#define K_MSEC(ms) (ms)
static int64_t now;
static int64_t k_uptime_get(void) { return now; }
static uint32_t k_uptime_get_32(void) { return (uint32_t)now; }
#define k_msleep(ms) (now += (ms))
#define sensor_get_accel_odr() 100.0f
#define sensor_get_gyro_odr() 100.0f

#include "../fork/tracker/src/util.c"
#include "sensor/calibration/ellipsoid.c"
#include "sensor/calibration/imu_calibration.h"
#include "connection/tracker_events.h"
#define cal_event_step(...)
#define cal_event_end(...)
#define tracker_events_notify()
#define sensor_calibration_current_operation() 0
#define sensor_calibration_current_feedback() ((struct led_token){0})
#define sensor_calibration_result(...)
#define sensor_calibration_stage(...)
#define sensor_operation_result(owner, result, applied) (result)
#define led_begin(...) ((struct led_token){0})
#define sensor_calibration_generation_valid(generation) true
#define sensor_calibration_invalidate_requests()
#define sensor_calibration_invalidate_kind(...)

#include "sensor/calibration/bias_collect.c"
#include "sensor/calibration/cal_mag.c"

bool sensor_peek_accel(float a[3]) { return false; }
int sensor_wait_gyro(struct sensor_gyro_sample *g, k_timeout_t t) { return -1; }
static unsigned attempt, sample;
int sensor_wait_accel_observation(struct sensor_accel_observation *obs, k_timeout_t t)
{
	/* Slow drift: adjacent observations differ by just 0.001 g. */
	*obs = (struct sensor_accel_observation){
		.v = {now < 2400 ? now * 0.00005f : 0, 0, 1},
		.sequence = now, .observed_ms = now,
	};
	return 0;
}
void sensor_discard_pending_accel(void)
{
	assert(now >= 4400); /* Two full seconds of stillness after the drift. */
	assert(++attempt <= 2);
	sample = 0;
}
int sensor_wait_accel(float a[3], k_timeout_t t)
{
	/* First capture drifts out of tolerance in small steps. Retry jitters
	 * within tolerance of the pose, but not of the preceding sample. */
	++sample;
	a[0] = attempt == 1 ? sample * 0.011f : (sample % 2 ? 0.02f : -0.02f);
	a[1] = 0;
	a[2] = 1;
	now += 10;
	return 0;
}

struct k_spinlock { bool held; };
typedef int k_spinlock_key_t;
#define k_spin_lock(lock) (assert(!(lock)->held), (lock)->held = true, 1)
#define k_spin_unlock(lock, key) do { assert((key) && (lock)->held); (lock)->held = false; } while (0)
#define K_MUTEX_DEFINE(name) bool name
#define k_mutex_lock(lock, timeout) do { assert(!*(lock)); *(lock) = true; } while (0)
#define k_mutex_unlock(lock) do { assert(*(lock)); *(lock) = false; } while (0)
#define sys_warm_transaction_begin()
#define sys_warm_transaction_end(...)
#define retained_update()
#define MAIN_GYRO_BIAS_ID 1
#define MAIN_ACC_6_BIAS_ID 2
static struct { float gyroBias[3], accBAinv[4][3]; int fusion_id; } storage, *retained = &storage;
static int sys_write(uint16_t id, void *dst, const void *src, size_t len);
#include "sensor/calibration/imu_calibration.c"

static int sys_write(uint16_t id, void *dst, const void *src, size_t len)
{
	assert(persistence_lock && !coefficient_lock.held);
	assert(sensor_calibration_reset_imu() == -EBUSY); /* No replacement during flash. */
	if (id == MAIN_GYRO_BIAS_ID) {
		assert(src == pending.coefficients.gyro_bias && len == sizeof(storage.gyroBias));
	} else {
		assert(id == MAIN_ACC_6_BIAS_ID);
		assert(src == pending.coefficients.accel_matrix && len == sizeof(storage.accBAinv));
	}
	memcpy(dst, src, len);
	return 0;
}

int main(void)
{
	float matrix[4][3];
	int poses;
	/* Only one distinct orientation: time out with one clean partial capture. */
	assert(sensor_calibration_collect_accel_poses(matrix, &poses) == -3);
	assert(attempt == 2 && poses == 1 && accel.count == SAMPLES_PER_ORIENTATION);
	assert(fabs(accel.fit.rhs[5]) < 1e-10); /* No x bias from the rejected attempt. */

	sensor_calibration_identity_accel(storage.accBAinv);
	sensor_calibration_imu_load();
	sensor_calibration_set_consumer_ready(true);
	const float bias[3] = {1, 2, 3};
	struct led_token feedback = {0};
	assert(!sensor_calibration_commit_bias(bias, true, 0, feedback, 0, 0));
	assert(sensor_calibration_apply_pending() == SENSOR_CALIBRATION_BIAS_CHANGED);
	sensor_calibration_persist_pending();
	assert(!memcmp(storage.gyroBias, bias, sizeof(bias)));
	sensor_calibration_identity_accel(matrix);
	matrix[0][0] = 0.125f;
	assert(!sensor_calibration_commit_accel(matrix, 0, feedback, false, 0));
	assert(sensor_calibration_apply_pending() == SENSOR_CALIBRATION_FRAME_CHANGED);
	sensor_calibration_persist_pending();
	assert(!memcmp(storage.accBAinv, matrix, sizeof(matrix)));
	const float transient[3] = {4, 5, 6};
	assert(!sensor_calibration_commit_bias(transient, false, 0, feedback, 0, 0));
	assert(sensor_calibration_apply_pending() == SENSOR_CALIBRATION_BIAS_CHANGED);
	sensor_calibration_persist_pending();
	assert(!memcmp(storage.gyroBias, bias, sizeof(bias)));
	return 0;
}
