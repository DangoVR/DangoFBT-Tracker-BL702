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
#include "globals.h"
#include "connection/tracker_events.h"
#include "sensor/sensor.h"
#include "system/system.h"
#include "system/watchdog.h"
#include "util.h"
#include <errno.h>

#include <math.h>
#include <string.h>

#if CONFIG_CMSIS_DSP
#include <arm_math.h>
#endif

#include "ellipsoid.h"

#include "bias_collect.h"
#include "cal_mag.h"
#include "cal_sample.h"
#include "calibration.h"
#if CONFIG_SENSOR_USE_MAGNETOMETER
#include "mag_common.h"
#include "online_mag.h"
#endif

LOG_MODULE_REGISTER(cal_mag, LOG_LEVEL_INF);

static struct accel_capture {
	struct ellipsoid fit;
	double norm_sum;
	unsigned count;
} accel;


#if CONFIG_SENSOR_USE_MAGNETOMETER
/* Owned here; declared in mag_common.h for online_mag / calibration glue. */
uint8_t magneto_progress;

static unsigned sample_count;
static uint8_t mag_cal_coverage;
static float last_raw[3], raw_min[3], raw_max[3];

static void manual_finish(uint16_t op, struct led_token feedback, uint8_t phase, uint8_t reason)
{
	sensor_calibration_samples_end();
	magneto_reset();
	set_status(SYS_STATUS_CALIBRATION_RUNNING, false);
	if (reason != CAL_REASON_NONE) {
		sensor_calibration_result(feedback, LED_FAILED);
		cal_event_end(op, CAL_OUTCOME_FAILED, phase, reason);
	}
	tracker_events_notify();
}

static void manual_cancelled(uint16_t op, struct led_token feedback)
{
	sensor_calibration_samples_end();
	magneto_reset();
	set_status(SYS_STATUS_CALIBRATION_RUNNING, false);
	cal_event_end(op, CAL_OUTCOME_CANCELLED, CAL_PHASE_APPLY_PENDING, CAL_REASON_RESET);
	sensor_calibration_result(feedback, LED_CANCELLED);
	tracker_events_notify();
}

int sensor_calibrate_mag(void)
{
	const uint16_t op = sensor_calibration_current_operation();
	const struct led_token feedback = sensor_calibration_current_feedback();
	const uint32_t generation = sensor_calibration_current_generation();
	if (!sensor_calibration_generation_valid(generation)) {
		manual_cancelled(op, feedback);
		return -ECANCELED;
	}

	if (!get_status(SYS_STATUS_CALIBRATION_RUNNING)) {
		set_status(SYS_STATUS_CALIBRATION_RUNNING, true);
	}

	float m[3];
	float m_inv[4][3];
	if (sensor_wait_mag(m, K_MSEC(1000))) {
		manual_finish(op, feedback, CAL_PHASE_COLLECT, CAL_REASON_SAMPLE_TIMEOUT);
		return -1; // Timeout
	}
	/* Only magnetic motion adds information to the fit. Use a raw chord
	 * instead of angular change about an unknown hard-iron center. Rolling
	 * around the field vector must not fill the history with duplicates. */
	float chord2 = 0;
	for (unsigned i = 0; i < 3; i++) {
		float d = last_raw[i] - m[i];
		chord2 += d*d;
	}
	if (sample_count && chord2 < .04f*.04f) return 1;
	if (!mag_manual_store(sample_count, m)) return 1;

	float span = 1;
	for (unsigned i = 0; i < 3; i++) {
		last_raw[i] = m[i];
		raw_min[i] = sample_count ? fminf(m[i], raw_min[i]) : m[i];
		raw_max[i] = sample_count ? fmaxf(m[i], raw_max[i]) : m[i];
		span = fminf(span, raw_max[i] - raw_min[i]);
	}
	sample_count++;
	/* Extrema drive progress only. Acceptance requires well-distributed
	 * inliers in the current window, even after old samples roll out. */
	float progress = fminf(span / .5f, (float)sample_count / MAG_CAL_SLOTS);
	unsigned coverage = (unsigned)(10 * fminf(progress, 1)) * 10;
	if (coverage > mag_cal_coverage) {
		mag_cal_coverage = coverage;
		cal_event_step(op, CAL_PHASE_COVERAGE, coverage);
		tracker_events_notify();
	}
	/* Manual fits lack the online holdout. Fill the entire window before
	 * trusting a fit, then replace a quarter of it between retries. */
	if (sample_count < MAG_CAL_SLOTS || sample_count % MAG_CAL_TRIAL_INTERVAL) return 1;

	watchdog_cal_wait();
	bool fitted = mag_manual_solve(m_inv);
	watchdog_feed(WDT_CHANNEL_CALIBRATION);
	if (!fitted) {
		LOG_INF("Mag cal: keep rotating through all orientations (%u samples)", sample_count);
		return 1;
	}
	sensor_calibration_result(feedback, LED_STAGE_ACK);
	cal_event_step(op, CAL_PHASE_FIT, 0);
	sensor_calibration_stage(feedback, LED_PROCESSING);
	tracker_events_notify();

	wait_for_threads();
#if ZC_DIAGNOSTICS
	LOG_INF("Magnetometer matrix:");
	for (int i = 0; i < 3; i++) {
		LOG_INF(
			"%.5f %.5f %.5f %.5f",
			(double)m_inv[0][i],
			(double)m_inv[1][i],
			(double)m_inv[2][i],
			(double)m_inv[3][i]
		);
	}
#endif
	sys_warm_transaction_begin();
	if (!sensor_calibration_generation_valid(generation)) {
		sys_warm_transaction_end(false);
		manual_cancelled(op, feedback);
		return -ECANCELED;
	}
	if (sensor_calibration_validate_mag(m_inv, false)) {
		manual_finish(op, feedback, CAL_PHASE_FIT, CAL_REASON_INVALID_MODEL);
		sys_warm_transaction_end(false);
		return -1;
	}
	LOG_INF("Applying calibration");
	cal_event_step(op, CAL_PHASE_APPLY_PENDING, 0);
	tracker_events_notify();
	sensor_calibration_online_mag_retained_clear();
	magneto_online_replace_BAinv_and_reset(m_inv, op, feedback);
	sensor_fusion_reset_mag_ref();
	sensor_mag_ref_reset(); // Recompute magRef from new calibration
							// fusion invalidation not necessary
	int storage_err = sys_write(MAIN_MAG_BIAS_ID, &retained->magBAinv, m_inv, sizeof(retained->magBAinv));
	magneto_online_feedback_storage(feedback, storage_err);
	if (storage_err) {
		cal_event_step(op, CAL_PHASE_STORAGE, CAL_REASON_STORAGE_ERROR);
		tracker_events_notify();
	}
	sys_warm_transaction_end(false);

	LOG_INF("Finished calibration");
	manual_finish(op, feedback, CAL_PHASE_APPLY_PENDING, CAL_REASON_NONE);
	sensor_refresh_sensor_ids(); // Refresh reported mag status after calibration
	return 0;
}
#endif

void magneto_reset(void)
{
#if CONFIG_SENSOR_USE_MAGNETOMETER
	magneto_progress = 0;
	mag_cal_coverage = 0;
	sample_count = 0;
#endif
	memset(&accel, 0, sizeof(accel));
}

#if CONFIG_SENSOR_USE_ACCEL_CALIBRATION
// Number of samples per orientation
#define SAMPLES_PER_ORIENTATION 500

int accel_pose_solve(float out[4][3])
{
	if (!accel.count) return -EINVAL;
	if (accel.count < 9 * SAMPLES_PER_ORIENTATION) ellipsoid_diagonal_only(&accel.fit);
	return ellipsoid_solve(&accel.fit, accel.norm_sum / accel.count, out, NULL);
}

// Collect 18 distinct orientations; no fixed face/edge template is enforced.
#define CALIB_TARGET_SAMPLES 18
// Orientation difference threshold (cosine value).
// cos(25 degrees) ≈ 0.90. If dot product > 0.90, the angle between two directions is less than 25 degrees, considered
// duplicate.
#define MIN_ORIENTATION_DIFF_COS 0.90f
// Acceleration threshold for determining stationary state
#define THRESHOLD_ACC 0.02f
// Timeout for waiting for new pose (30 seconds in milliseconds)
#define CALIB_POSE_TIMEOUT_MS 30000
typedef struct {
	float x, y, z;
} Vector3;

int sensor_calibration_collect_accel_poses(float a_inv[][3], int *captured_count_out)
{
	const uint16_t op = sensor_calibration_current_operation();
	const struct led_token feedback = sensor_calibration_current_feedback();
	int64_t last_motion_event = -1000;
	float rawData[3];
	float pre_acc[3] = {0};
	struct accel_rest_state rest_state = {0};
	struct sensor_accel_observation observation;
	float rate = sensor_get_accel_odr() / CONFIG_SENSOR_ACCEL_OVERSAMPLING;
	/* Allow three output periods and two polling intervals, up to the existing wait timeout. */
	uint32_t max_gap_ms = isfinite(rate) && rate > 0.0f
		? (uint32_t)fminf(1000.0f, fmaxf(100.0f, 40.0f + ceilf(3000.0f / rate)))
		: 1000U;

	Vector3 captured_dirs[CALIB_TARGET_SAMPLES];
	int captured_count = 0;
	int64_t last_new_pose_time = k_uptime_get(); // Track time of last new pose

	// Initialize output parameter
	if (captured_count_out) {
		*captured_count_out = 0;
	}

	magneto_reset();

	LOG_INF("Starting accelerometer calibration (Target: %d orientations)", CALIB_TARGET_SAMPLES);
	LOG_INF("Please rotate device to random orientations and hold still.");

	// Main loop: until target number of samples collected
	while (captured_count < CALIB_TARGET_SAMPLES) {

		cal_event_step(op, CAL_PHASE_WAIT_POSE, captured_count + 1);
		tracker_events_notify();
		// 1. Wait for device to be stationary
		sensor_calibration_stage(feedback, LED_WAIT_MOVE);
		bool pose_timeout = false;
		while (1) {
			/* Check for timeout - no new pose in CALIB_POSE_TIMEOUT_MS */
			if ((k_uptime_get() - last_new_pose_time) > CALIB_POSE_TIMEOUT_MS) {
				LOG_WRN("Timeout: No new pose detected for %d seconds", CALIB_POSE_TIMEOUT_MS / 1000);
				pose_timeout = true;
				break;
			}

			if (sensor_wait_accel_observation(&observation, K_MSEC(1000))) {
				cal_event_end(op, CAL_OUTCOME_FAILED, CAL_PHASE_WAIT_POSE, CAL_REASON_SAMPLE_TIMEOUT);
				tracker_events_notify();
				return -2; // Timeout, magneto state not handled here
			}

			watchdog_feed(WDT_CHANNEL_CALIBRATION); /* Serviced sample; no motion required. */
			int rest = isAccRest(&observation, k_uptime_get_32(), max_gap_ms, THRESHOLD_ACC, &rest_state);
			memcpy(rawData, observation.v, sizeof(rawData));
			memcpy(pre_acc, rawData, sizeof(rawData));

			if (rest == 1) {
				// Device is stationary, now check if this pose is new
				// Calculate current vector magnitude
#if CONFIG_CMSIS_DSP
				float norm_sq;
				arm_dot_prod_f32(rawData, rawData, 3, &norm_sq);
				float norm;
				arm_sqrt_f32(norm_sq, &norm);
#else
				float norm = sqrtf(rawData[0] * rawData[0] + rawData[1] * rawData[1] + rawData[2] * rawData[2]);
#endif
				if (norm < 0.1f) {
					continue; // Prevent division by zero (unlikely under gravity)
				}

				// Normalize current vector
				float curr_dir_x = rawData[0] / norm;
				float curr_dir_y = rawData[1] / norm;
				float curr_dir_z = rawData[2] / norm;

				bool is_duplicate = false;
				// Compare with historical data
				for (int i = 0; i < captured_count; i++) {
					// Calculate cosine of angle using dot product
					float dot = curr_dir_x * captured_dirs[i].x + curr_dir_y * captured_dirs[i].y
							  + curr_dir_z * captured_dirs[i].z;

					// If dot product is close to 1, the directions are almost the same,
					// or a slight wobble of a previous direction
					if (dot > MIN_ORIENTATION_DIFF_COS) {
						is_duplicate = true;
						break;
					}
				}

				if (!is_duplicate) {
					// This is a new valid pose! Break the wait loop and start capturing data
					// Save this direction vector
					captured_dirs[captured_count].x = curr_dir_x;
					captured_dirs[captured_count].y = curr_dir_y;
					captured_dirs[captured_count].z = curr_dir_z;
					break;
				}
				// Repeated orientations are normal attempts, not failures.
				sensor_calibration_stage(feedback, LED_WAIT_MOVE);
				k_msleep(100); // Debounce slightly
			}
			k_msleep(20);
		}

		// Check if we timed out waiting for a new pose
		if (pose_timeout) {
			if (captured_count_out) {
				*captured_count_out = captured_count;
			}
			// Return -3 for timeout with captured_count available for partial save decision
			return -3;
		}

		// Reset timeout counter when a new valid pose is found
		last_new_pose_time = k_uptime_get();

		/* Only the calibration worker collects poses. Keep rollback storage
		 * off its stack while preserving accepted-sample addition order. */
		static struct accel_capture committed;
		committed = accel;

		LOG_INF("Capturing pose %d/%d...", captured_count + 1, CALIB_TARGET_SAMPLES);
		cal_event_step(op, CAL_PHASE_CAPTURE_POSE, captured_count + 1);
		tracker_events_notify();
		sensor_calibration_stage(feedback, LED_COLLECT_STILL);
		sensor_discard_pending_accel();

		int sample_idx = 0;
		while (sample_idx < SAMPLES_PER_ORIENTATION) {
			if (sensor_wait_accel(rawData, K_MSEC(1000))) {
				cal_event_end(op, CAL_OUTCOME_FAILED, CAL_PHASE_CAPTURE_POSE, CAL_REASON_SAMPLE_TIMEOUT);
				tracker_events_notify();
				return -2;
			}

			watchdog_feed(WDT_CHANNEL_CALIBRATION);
			if (!v_epsilon(rawData, pre_acc, 0.03f)) {
				LOG_INF("Motion detected during capture, retrying...");
				int64_t now = k_uptime_get();
				if (now - last_motion_event >= 1000) {
					last_motion_event = now;
					cal_event_step(op, CAL_PHASE_RETRY, CAL_REASON_MOTION);
					tracker_events_notify();
				}
				sample_idx = -1;
				break;
			}
			memcpy(pre_acc, rawData, sizeof(rawData));

			ellipsoid_add(&accel.fit, rawData, 1);
			double x = rawData[0], y = rawData[1], z = rawData[2];
			accel.norm_sum += sqrt(x*x + y*y + z*z);
			accel.count++;

			sample_idx++;

			if (sample_idx % 50 == 0) {
				printk(".");
			}
		}

		if (sample_idx == -1) {
			accel = committed;
			rest_state.initialized = false;
			continue;
		}

		captured_count++;
		rest_state.initialized = false;
		cal_event_step(op, CAL_PHASE_POSE_DONE, captured_count);
		tracker_events_notify();
		sensor_calibration_result(feedback, LED_STAGE_ACK);
		sensor_calibration_stage(feedback, LED_WAIT_MOVE);
		LOG_INF("Pose %d saved!", captured_count);

		k_msleep(500);
	}

	if (captured_count_out) {
		*captured_count_out = captured_count;
	}

	LOG_INF("Calculating calibration matrix...");
	cal_event_step(op, CAL_PHASE_FIT, 0);
	sensor_calibration_stage(feedback, LED_PROCESSING);
	tracker_events_notify();

	wait_for_threads();
	watchdog_cal_wait();
	int err = accel_pose_solve(a_inv);
	watchdog_feed(WDT_CHANNEL_CALIBRATION);

	magneto_reset();
	if (err) {
		cal_event_end(op, CAL_OUTCOME_FAILED, CAL_PHASE_FIT, CAL_REASON_FIT_ERROR);
		tracker_events_notify();
		return err;
	}

	LOG_INF("Calibration calculation complete.");
	return 0;
}
#endif
