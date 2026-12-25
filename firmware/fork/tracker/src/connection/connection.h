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
#ifndef SLIMENRF_CONNECTION
#define SLIMENRF_CONNECTION
#include <stdbool.h>
#include <stdint.h>
#include <math.h>

#ifndef ZC_PATH_DIAG
#define ZC_PATH_DIAG 0
#endif
/* First binary32 dot above cos(epsilon/2): same strict angular thresholds
 * as 2*acosf(abs(dot)) < epsilon, without two acosf calls per publication. */
#define POSE_MOTION_DOT  0x1.fffffcp-1f /* 0.001 rad */
#define POSE_PRECISE_DOT 0x1.ffff98p-1f /* 0.005 rad */
static inline bool pose_near(const float a[4], const float b[4], float threshold)
{
	return fabsf(a[0]*b[0] + a[1]*b[1] + a[2]*b[2] + a[3]*b[3]) >= threshold;
}

enum pose_update { POSE_IDLE, POSE_MOTION, POSE_HEARTBEAT };
static inline enum pose_update pose_update_kind(const float q[4], const float previous[4], bool accel_changed,
                                               int64_t elapsed_ms, int heartbeat_ms)
{
	if (accel_changed || !pose_near(q, previous, POSE_MOTION_DOT)) return POSE_MOTION;
	return elapsed_ms >= heartbeat_ms ? POSE_HEARTBEAT : POSE_IDLE;
}

uint32_t get_ping_interval_ms(void);
void connection_print_ping_stats(void);
#ifdef ZC_BOARD_BL702S
void connection_print_pose_counts(void);
#endif
#if ZC_PATH_DIAG
void sensor_print_path_window(void);
#endif
/** Force the next PING to run immediately without old receiver-time slot gating. */
void connection_request_ping_resync(void);
/** Wake the single connection owner for newly due event work. */
void connection_tracker_event_wake(void);
/* Recompute maintenance facts after applied raw/debug/bench/capture changes. */
void connection_feedback_maintenance_update(void);

uint8_t connection_get_id(void);
void connection_set_id(uint8_t id);

void connection_update_sensor_ids(int imu_id, int mag_id);
/* NULL q leaves QA unchanged; NULL m leaves mag unchanged. */
void connection_publish_pose(const float *q, const float *a, const float *m);
void connection_update_sensor_temp(float temp);
void connection_update_battery(bool battery_available, bool plugged, bool charged, uint32_t battery_pptt, int battery_mV);
void connection_update_status(int status);


// Raw sensor data collection (runtime controlled via PONG command)

bool connection_get_data_collection(void);
bool connection_get_data_collection_batch(void);
uint16_t connection_get_data_collection_batch_rate(void);


#if CONFIG_CONNECTION_RAW_COLLECTION
struct raw_imu_sample {
	float gyr_quat[4];  // accumulated raw gyro quaternion (w,x,y,z)
	float accel[3];     // g from fifo_process
	float temp_c;       // T-Cal temperature in deg C for raw data collection
};

// Enable/disable data collection (called from PONG command handler)
void connection_set_data_collection(bool enable);

// Returns -EBUSY for an active session's rate change; stop before restarting.
int connection_set_data_collection_batch(bool enable, uint16_t rate_hz);

/* Restart identity only, not a coherent snapshot of activity or batch settings. */
uint32_t connection_get_raw_collection_session(void);

// Queue a raw IMU sample for transmission (called from sensor thread).
// Samples during the first five seconds of a session are intentionally
// discarded while metadata/calibration establishes the recording baseline.
void connection_queue_raw_sample(const struct raw_imu_sample *sample);
bool connection_raw_collection_startup_done(void);

// Queue uncalibrated magnetometer data for body-frame raw transport.
#if CONFIG_SENSOR_USE_MAGNETOMETER
void connection_queue_raw_mag(const float mag[3]);
#endif
/* Raw meta: gyro_odr = raw TX rate (fusion INT_merge Hz); chip/fusion Hz after mag_id. */
void connection_send_raw_metadata(float gyro_range, float accel_range,
				  float gyro_odr, float accel_odr,
				  float mag_odr, uint8_t imu_id, uint8_t mag_id,
				  float chip_gyro_hz, float fusion_gyro_hz);

/* Queue a receiver-requested metadata/calibration subset. The connection
 * thread owns transmission; calls are safe from ESB event context. */
void connection_request_raw_metadata(uint8_t mask, uint8_t chunk, uint16_t token);

/* ISR/thread-safe, bounded and non-sleeping. 0 = queued or already pending,
 * -ENOSPC = full (new request dropped), -EACCES = inactive or batch mode.
 * Connection owns deduplication, FIFO order and session resets; history
 * validity is checked by its sending thread, never by the ISR. */
int connection_request_raw_retransmit(uint16_t sequence);

// Drain queued raw data and transmit (called from connection thread)
// Returns true if a packet was sent or an admission was deliberately retried.
bool connection_process_raw_data(void);
#endif


#endif
