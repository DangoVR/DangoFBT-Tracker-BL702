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
#include "sensor/sensor.h"
#include "sensor/calibration/calibration.h"
#if CONFIG_CONNECTION_RAW_COLLECTION && CONFIG_SENSOR_USE_MAGNETOMETER
#include "sensor/calibration/online_mag.h"
#endif
#include "connection.h"
#include "util.h"
#include "esb.h"
#include "network_ticks.h"
#include "sensor_data_snapshot.h"
#include "zc_serial.h"
#include "tracker_events.h"
#if CONFIG_CONNECTION_RAW_COLLECTION
#include "raw_retx.h"
#endif
#include "tdma.h"
#include "build_defines.h"
#include "retained.h"
#include "system/battery_tracker.h"
#include "system/test_mode.h"
#include "system/esb_ota.h"
#include "system/led.h"
#if defined(CONFIG_TDMA_DIAGNOSTICS)
#include "radio_capture.h"
#endif

#include <math.h>
#include <stdbool.h>
#include <string.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/reboot.h>

#include "zc_watchdog.h"

#if ZC_PATH_DIAG
/* Sample from the debugger/console outside the timed path. Age is sampled
 * immediately after a successful kick returns, in local mtimer us. */
volatile struct {
	uint32_t unique, repeats, wakes, pack_cycles, skipped, age_us, max_age_us;
} zc_path_stats;
/* Replanning the same frame after a wake is not a skipped slot. */
static uint32_t planned_generation, planned_frame;
static bool planned_not_sent;
static void path_plan(const struct zc_tx_plan *p)
{
	if (planned_not_sent && (p->generation != planned_generation || p->frame != planned_frame))
		zc_path_stats.skipped++;
	planned_generation = p->generation;
	planned_frame = p->frame;
	planned_not_sent = true;
}
static inline uint32_t path_cycles(void)
{
	uint32_t n;
	__asm__ volatile("rdcycle %0" : "=r"(n) :: "memory");
	return n;
}
#endif
static uint8_t tracker_id, batt, batt_v, sensor_temp, imu_id, mag_id, tracker_status;
static sensor_data_capture_t latest_pose;
static volatile bool test_armed;
static struct info_schedule info;
static atomic_t info_restart = ATOMIC_INIT(1);
static bool sensor_ids_set = false; /* true after connection_update_sensor_ids() first called */


static uint8_t packet_sequence = 0;
static atomic_t next_ping_deadline_ms = ATOMIC_INIT(0);
static atomic_t ping_server_phase_aligned = ATOMIC_INIT(0);
static uint32_t ping_interval_ms = PING_INTERVAL_MS;
static uint32_t ping_aligned_interval_ms;

#define PING_RESYNC_MIN_INTERVAL_MS 500
#define PING_QUEUE_RETRY_MS 50
#define PING_SERVER_PHASE_TOLERANCE_MS 2

static struct {
	atomic_t due;
	atomic_t attempts;
	atomic_t queue_ok;
	atomic_t queue_fail;
	atomic_t retry_deferred;
	atomic_t attempts_in_window;
	atomic_t attempts_rate_max;
	atomic_t window_started_ms;
} ping_sched_stats;
static atomic_t ping_resync_requested;

static uint32_t ping_phase_ms(uint32_t interval_ms)
{
	if (interval_ms == 0) {
		return 0;
	}
	return ((uint32_t)(tracker_id % TDMA_MAX_TRACKERS) * interval_ms) / TDMA_MAX_TRACKERS;
}

static uint32_t ping_next_periodic_deadline(uint32_t previous_deadline, uint32_t now, uint32_t interval_ms)
{
	uint32_t next = previous_deadline + interval_ms;
	if ((int32_t)(next - now) <= 0) {
		next = now + interval_ms;
	}
	return next;
}

static uint32_t ping_server_phase_delay_ms(uint32_t interval_ms)
{
	struct esb_network_clock clock;
	if (interval_ms == 0 || !esb_get_network_clock(&clock)) {
		return 0;
	}

	uint32_t interval_ticks = net_ticks_from_ms_near32(interval_ms);
	uint32_t phase_ticks
		= net_ticks_from_ms_near32(ping_phase_ms(interval_ms));
	uint32_t server_phase_ticks = clock.receiver_ticks % interval_ticks;
	uint32_t delay_ticks = phase_ticks >= server_phase_ticks ? phase_ticks - server_phase_ticks
											  : interval_ticks - server_phase_ticks + phase_ticks;
	uint32_t delay_ms = net_ticks_to_ms_ceil32(delay_ticks);
	if (delay_ms <= PING_SERVER_PHASE_TOLERANCE_MS) {
		delay_ms += interval_ms;
	}
	return delay_ms;
}

static void ping_stats_attempt(uint32_t now)
{
	uint32_t window_started_ms = (uint32_t)atomic_get(&ping_sched_stats.window_started_ms);
	if (window_started_ms == 0) {
		atomic_set(&ping_sched_stats.window_started_ms, (atomic_val_t)now);
	} else if (now - window_started_ms >= 1000) {
		uint32_t attempts = (uint32_t)atomic_set(&ping_sched_stats.attempts_in_window, 0);
		uint32_t max_rate = (uint32_t)atomic_get(&ping_sched_stats.attempts_rate_max);
		if (attempts > max_rate) {
			atomic_set(&ping_sched_stats.attempts_rate_max, (atomic_val_t)attempts);
		}
		atomic_set(&ping_sched_stats.window_started_ms, (atomic_val_t)now);
	}
	atomic_inc(&ping_sched_stats.attempts_in_window);
}

static void connection_signal_wake(void);

void connection_request_ping_resync(void)
{
	/* Called from ESB event context. The connection thread owns the deadline. */
	atomic_set(&info_restart, 1);
	atomic_set(&ping_resync_requested, 1);
	atomic_set(&ping_server_phase_aligned, 0);
	ping_aligned_interval_ms = 0;
	atomic_set(&next_ping_deadline_ms, (atomic_val_t)k_uptime_get_32());
	connection_signal_wake();
}

void connection_print_ping_stats(void)
{
	uint32_t attempts_in_window = (uint32_t)atomic_get(&ping_sched_stats.attempts_in_window);
	uint32_t max_rate = (uint32_t)atomic_get(&ping_sched_stats.attempts_rate_max);
	if (attempts_in_window > max_rate) {
		max_rate = attempts_in_window;
	}
	printk(
		"PING SCHED due=%u attempt=%u queue_ok=%u queue_fail=%u retry_deferred=%u rate_max=%u/s next_ms=%u phase_ms=%u aligned=%u resync_pending=%u\n",
		(uint32_t)atomic_get(&ping_sched_stats.due),
		(uint32_t)atomic_get(&ping_sched_stats.attempts),
		(uint32_t)atomic_get(&ping_sched_stats.queue_ok),
		(uint32_t)atomic_get(&ping_sched_stats.queue_fail),
		(uint32_t)atomic_get(&ping_sched_stats.retry_deferred),
		max_rate,
		(uint32_t)atomic_get(&next_ping_deadline_ms),
		ping_phase_ms(get_ping_interval_ms()),
		(uint32_t)atomic_get(&ping_server_phase_aligned),
		(uint32_t)atomic_get(&ping_resync_requested)
	);
#if ZC_PATH_DIAG
	sensor_print_path_window();
	printk("POSE unique=%u repeat=%u wakes=%u pack_cycles=%u skipped=%u age_us=%u max_age_us=%u\n",
		zc_path_stats.unique, zc_path_stats.repeats, zc_path_stats.wakes, zc_path_stats.pack_cycles,
		zc_path_stats.skipped, zc_path_stats.age_us, zc_path_stats.max_age_us);
#endif
}

LOG_MODULE_REGISTER(connection, LOG_LEVEL_INF);

uint32_t get_ping_interval_ms(void)
{
	return ping_interval_ms + esb_get_ping_backoff_ms();
}

static void connection_thread(void);
K_THREAD_DEFINE(connection_thread_id, 2048, connection_thread, NULL, NULL, NULL, CONNECTION_THREAD_PRIORITY, K_FP_REGS, 0);

uint8_t connection_get_id(void)
{
	return tracker_id;
}

void connection_set_id(uint8_t id)
{
	tracker_id = id;
	atomic_set(&ping_server_phase_aligned, 0);
	ping_aligned_interval_ms = 0;
	atomic_set(
		&next_ping_deadline_ms,
		(atomic_val_t)(k_uptime_get_32() + ping_phase_ms(PING_INTERVAL_MS))
	);
	tdma_init(id);
	atomic_set(&info_restart, 1);
}

enum sub_packet_type {
	SUB_PACKET_INFO = 0,
	SUB_PACKET_QUAT_ACCEL = 1,
	SUB_PACKET_COMPACT_QUAT = 2,
	SUB_PACKET_STATUS = 3,
	SUB_PACKET_QUAT_MAG = 4,
	SUB_PACKET_RUNTIME = 5,
};

/*
 * Sub-packet data sizes (payload only, excluding type byte).
 * These define how much data each sub-packet type contributes
 * when embedded inside a composite packet.
 */
#define SUB_DATA_LEN_INFO 13    /* type 0: batt..patch (no rssi) */
#define SUB_DATA_LEN_QUAT 14    /* type 1: q0-q3 + a0-a2 */
#define SUB_DATA_LEN_COMPACT 13 /* type 2: batt+temp+q_buf+a (no rssi) */
#define SUB_DATA_LEN_STATUS 2   /* type 3: svr_stat + status */
#define SUB_DATA_LEN_MAG 14     /* type 4: q0-q3 + m0-m2 */
#define SUB_DATA_LEN_RUNTIME 8  /* type 5: remaining runtime estimate */

/* Fill sub-packet payload (without type/id prefix) into buf, return bytes written */
static int fill_sub_info(uint8_t *buf, const sensor_data_capture_t *capture)
{
	(void)capture;
	buf[0] = batt;
	buf[1] = batt_v;
	buf[2] = sensor_temp;
	buf[3] = FW_BOARD;
	buf[4] = FW_MCU;
	buf[5] = 0; /* resv */
	buf[6] = imu_id;
	buf[7] = mag_id;
	sys_put_le16(((BUILD_YEAR - 2020) & 127) << 9 | (BUILD_MONTH & 15) << 5 | (BUILD_DAY & 31), &buf[8]);
	buf[10] = FW_VERSION_MAJOR & 255;
	buf[11] = FW_VERSION_MINOR & 255;
	buf[12] = FW_VERSION_PATCH & 255;
	return SUB_DATA_LEN_INFO;
}

static int fill_sub_quat_accel(uint8_t *buf, const sensor_data_capture_t *capture)
{
	pose_encode_qa(buf, capture);
	return SUB_DATA_LEN_QUAT;
}

static int fill_sub_compact_quat(uint8_t *buf, const sensor_data_capture_t *capture)
{
	buf[0] = batt;
	buf[1] = batt_v;
	buf[2] = sensor_temp;
	float v[3] = {0};
	q_fem(capture->q, v);
	pose_encode_compact(buf + 3, v, capture->a);
	return SUB_DATA_LEN_COMPACT;
}

static int fill_sub_status(uint8_t *buf, const sensor_data_capture_t *capture)
{
	(void)capture;
	uint8_t status = tracker_status;
	buf[0] = status & (SYS_STATUS_SENSOR_ERROR | SYS_STATUS_SYSTEM_ERROR) ? SVR_STATUS_ERROR : SVR_STATUS_OK;
	buf[1] = status;
	return SUB_DATA_LEN_STATUS;
}

#if CONFIG_SENSOR_USE_MAGNETOMETER
static int fill_sub_mag(uint8_t *buf, const sensor_data_capture_t *capture)
{
	sys_put_le16(TO_FIXED_15(capture->q[1]), &buf[0]);
	sys_put_le16(TO_FIXED_15(capture->q[2]), &buf[2]);
	sys_put_le16(TO_FIXED_15(capture->q[3]), &buf[4]);
	sys_put_le16(TO_FIXED_15(capture->q[0]), &buf[6]);
	sys_put_le16(TO_FIXED_10(capture->m[0]), &buf[8]);
	sys_put_le16(TO_FIXED_10(capture->m[1]), &buf[10]);
	sys_put_le16(TO_FIXED_10(capture->m[2]), &buf[12]);
	return SUB_DATA_LEN_MAG;
}
#endif

static uint64_t prepared_runtime_us;
static int fill_sub_runtime(uint8_t *buf, const sensor_data_capture_t *capture)
{
	(void)capture;
	memcpy(buf, &prepared_runtime_us, sizeof(prepared_runtime_us));
	return SUB_DATA_LEN_RUNTIME;
}

typedef int (*sub_fill_fn)(uint8_t *buf, const sensor_data_capture_t *capture);

struct sub_packet_desc {
	uint8_t data_len;
	sub_fill_fn fill;
};

static const struct sub_packet_desc sub_packet_table[] = {
	[SUB_PACKET_INFO] = {SUB_DATA_LEN_INFO, fill_sub_info},
	[SUB_PACKET_QUAT_ACCEL] = {SUB_DATA_LEN_QUAT, fill_sub_quat_accel},
	[SUB_PACKET_COMPACT_QUAT] = {SUB_DATA_LEN_COMPACT, fill_sub_compact_quat},
	[SUB_PACKET_STATUS] = {SUB_DATA_LEN_STATUS, fill_sub_status},
#if CONFIG_SENSOR_USE_MAGNETOMETER
	[SUB_PACKET_QUAT_MAG] = {SUB_DATA_LEN_MAG, fill_sub_mag},
#endif
	[SUB_PACKET_RUNTIME] = {SUB_DATA_LEN_RUNTIME, fill_sub_runtime},
};

static uint8_t get_server_constant_imu_id(int id)
{
	switch (id)
	{
	case IMU_BMI160:
		return SVR_IMU_BMI160;
	case IMU_BMI270:
		return SVR_IMU_BMI270;
	case IMU_BMI323:
		return 0;
	case IMU_MPU6050:
		return SVR_IMU_MPU6050;
	case IMU_MPU6500:
		return SVR_IMU_MPU6500;
	case IMU_MPU9250:
		return SVR_IMU_MPU9250;
	case IMU_ICM20948:
		return SVR_IMU_ICM20948;
	case IMU_ICM42688:
		return SVR_IMU_ICM42688;
	case IMU_ICM42686:
		// currently just report as 42688 since it's close enough and doesn't have a server constant yet
		// todo: add a proper constant for it in the server and update this
		return SVR_IMU_ICM42688;
	case IMU_ICM45686:
		return SVR_IMU_ICM45686;
	case IMU_ICM45688:
		return SVR_IMU_ICM45686; // compatible with driver, but not really
	case IMU_ISM330IS:
		return 0;
	case IMU_LSM6DS3:
		return 0;
	case IMU_LSM6DSM:
		return SVR_IMU_LSM6DS3TRC;
	case IMU_LSM6DSR:
		return SVR_IMU_LSM6DSR;
	case IMU_LSM6DSO:
		return SVR_IMU_LSM6DSO;
	case IMU_LSM6DST:
		return 0;
	case IMU_LSM6DSV:
		return SVR_IMU_LSM6DSV;
	case IMU_ISM330BX:
		return SVR_IMU_LSM6DSV; // not really
	default:
		return SVR_IMU_UNKNOWN;
	}
}

static uint8_t get_server_constant_mag_id(int id)
{
	if (id < 0)
		return SVR_MAG_STATUS_NOT_SUPPORTED;
	return sensor_get_mag_enabled() ? SVR_MAG_STATUS_ENABLED : SVR_MAG_STATUS_DISABLED;
}

void connection_update_sensor_ids(int imu, int mag)
{
	imu_id = get_server_constant_imu_id(imu);
	mag_id = get_server_constant_mag_id(mag);
	sensor_ids_set = true;
	atomic_set(&info_restart, 1);
	connection_signal_wake();
}

#ifdef ZC_BOARD_BL702S
/* Single connection task writer. Count launches of distinct QA snapshots,
 * independently of packet delivery or the number of samples in the FIFO. */
static uint32_t new_poses, repeated_poses;

void connection_print_pose_counts(void)
{
	unsigned long key = zc_atomic_lock();
	uint32_t fresh = new_poses, repeats = repeated_poses;
	zc_atomic_unlock(key);
	printk("Pose TX: %u new, %u repeated since boot\n", fresh, repeats);
}
#endif

void connection_publish_pose(const float *q, const float *a, const float *m)
{
	if (q && !v_finite(q, 4)) q = NULL;
	if (!q && !m) return;
	/* Only this producer changes latest_pose.q. Compare before masking. */
	bool precise = q && pose_near(q, latest_pose.q, POSE_PRECISE_DOT);
	uint32_t us = 0;
#if ZC_PATH_DIAG
	us = zc_time_us();
#endif
	if (pose_publish(&latest_pose, q, a, precise, m, us) && !test_armed)
		connection_signal_wake();
}

void connection_update_sensor_temp(float temp)
{
	// sensor_temp == zero means no data
#if CONFIG_SENSOR_USE_MAGNETOMETER
	if (sensor_get_mag_available() && sensor_get_mag_enabled()) {
		// temp hack to display fusion mag disturbance detection status
		if (sensor_fusion_get_mag_dist_detected()) {
			if (temp < 38.5f) { // assume normal operating should be below 38.5C
				temp
					= -temp; // invert temp to indicate mag disturbance, negative means disturbed, positive means normal
			}
		}
	}
#endif
	if (temp < -38.5f) {
		sensor_temp = 1;
	} else if (temp > 88.5f) {
		sensor_temp = 255;
	} else {
		sensor_temp = (uint8_t)((temp - 25) * 2 + 128.5f); // -38.5 - +88.5 -> 1-255
	}
}

// format for packet send
void connection_update_battery(
	bool battery_available,
	bool plugged,
	bool charged,
	uint32_t battery_pptt,
	int battery_mV
)
{
	if (!battery_available) // No battery, and voltage is <=1500mV
	{
		batt = 0;
		batt_v = 0;
		return;
	}

	battery_pptt /= 100;
	batt = battery_pptt;
	batt |= 0x80; // battery_available, server will show a battery indicator

	if (charged) { // 255, server will show fully charged indicator (not yet)
		batt = 255;
	}

	if (plugged) {                          // Charging
		battery_mV = MAX(battery_mV, 4310); // server will show a charging indicator
	}

	battery_mV /= 10;
	battery_mV -= 245;
	if (battery_mV < 0) { // Very dead but it is what it is
		batt_v = 0;
	} else if (battery_mV > 255) {
		batt_v = 255;
	} else {
		batt_v = battery_mV; // 0-255 -> 2.45-5.00V
	}
}

void connection_update_status(int status)
{
	/* Leaf callback under status_lock. The owner schedules status independently. */
	tracker_status = status;
}

//|b0      |b1      |b2      |b3      |b4      |b5      |b6      |b7      |b8      |b9
//|b10     |b11     |b12     |b13     |b14     |b15     | |type    |id      |packet data
//| |0       |id      |batt    |batt_v  |temp    |brd_id  |mcu_id  |resv    |imu_id
//|mag_id  |fw_date          |major   |minor   |patch   |rssi    | |1       |id      |q0
//|q1               |q2               |q3               |a0               |a1 |a2 | |2
//|id      |batt    |batt_v  |temp    |q_buf                              |a0 |a1 |a2
//|rssi    | |3      |id      |svr_stat|status  |resv |rssi    |
//| |4      |id      |q0               |q1               |q2               |q3               |m0 |m1 |m2 |
//| |5      |id      |runtime (uint64, us)                              |resv              |rssi |


#if CONFIG_CONNECTION_RAW_COLLECTION
/*
 * Raw sensor data collection subsystem.
 *
 * Runtime-controlled: activated via ESB_PONG_FLAG_DATA_COLLECT_ON command.
 * Sensor thread queues raw IMU/mag samples via message queues.
 * Connection thread drains them and sends ESB packets with floats.
 *
 * ESB raw meta (ESB_RAW_META_TYPE, RAW_PACKET_SIZE):
 *   [2-5]   gyro_range
 *   [6-9]   accel_range
 *   [10-13] gyro_odr / raw TX Hz (equals fusion INT_merge rate; host gyrTs)
 *   [14-17] accel_odr
 *   [18-21] mag_odr
 *   [22]    imu_id
 *   [23]    mag_id
 *   [24-27] chip_gyro_hz
 *   [28-31] fusion_gyro_hz (0 = omit)
 *
 * ESB raw IMU + gyrQuat (ESB_RAW_IMU_QUAT_TYPE, RAW_PACKET_SIZE):
 *   [0]    packet type
 *   [1]    tracker_id
 *   [2-3]  sequence (16-bit BE)
 *   [4-19] gyr_quat w,x,y,z (float × 4, accumulated raw integration)
 *   [20-31] accel x,y,z (float × 3, g)
 *   [32-43] mag x,y,z (float × 3, or zeros)
 *   [44]   flags (bit0: has_new_mag)
 *   [45-48] T-Cal temperature (float, deg C)
 *   [49-51] reserved
 */
#include <zephyr/sys/byteorder.h>

#define RAW_IMU_QUEUE_SIZE 16

struct raw_imu_queued {
	float gyr_quat[4];
	float accel[3];
	float temp_c;
	uint32_t session;
};

static char __noinit __aligned(4) _k_fifo_buf_raw_imu_msgq[
	RAW_IMU_QUEUE_SIZE * sizeof(struct raw_imu_queued)];
static STRUCT_SECTION_ITERABLE(k_msgq, raw_imu_msgq) =
	Z_MSGQ_INITIALIZER(raw_imu_msgq, _k_fifo_buf_raw_imu_msgq,
			   sizeof(struct raw_imu_queued), RAW_IMU_QUEUE_SIZE);

static uint16_t raw_sequence = 0;
static atomic_t data_collection_active;
static atomic_t data_collection_batch_active;
static uint16_t data_collection_batch_rate_hz;
static int64_t dc_conn_error_start;
/* While batch collection runs, fusion data only needs to keep the server
 * side minimally alive; 10 TPS leaves the radio almost fully to raw+TDMA.
 * 0 restores the built-in 100 TPS default on every batch exit path. */
#define DC_BATCH_FUSION_TPS 10U

/*
 * ARQ ring buffer: stores the last RAW_RING_SIZE sent packets for
 * retransmission. The packet's existing big-endian sequence at bytes 2..3 is
 * authoritative; the bitmap only records whether a slot contains a published
 * packet for the current collection session.
 */
#define RAW_RING_SIZE 128
#define RAW_PACKET_SIZE 52 /* Fixed size for raw meta / gyrQuat / cal payloads */
static uint8_t raw_ring[RAW_RING_SIZE][RAW_PACKET_SIZE];
static uint8_t raw_ring_valid_bits[(RAW_RING_SIZE + 7) / 8];
static uint8_t *raw_ring_get(uint16_t sequence)
{
	uint16_t index = sequence % RAW_RING_SIZE;
	uint8_t mask = (uint8_t)BIT(index & 7U);
	if ((raw_ring_valid_bits[index >> 3] & mask) == 0
		|| sys_get_be16(&raw_ring[index][2]) != sequence) {
		return NULL;
	}
	return raw_ring[index];
}

static void raw_ring_store(const uint8_t packet[RAW_PACKET_SIZE])
{
	uint16_t sequence = sys_get_be16(&packet[2]);
	uint16_t index = sequence % RAW_RING_SIZE;
	uint8_t mask = (uint8_t)BIT(index & 7U);
	uint8_t *valid_byte = &raw_ring_valid_bits[index >> 3];

	/* Invalidate before overwrite, then publish only after the complete
	 * packet (including its BE sequence) is in the slot. */
	*valid_byte &= (uint8_t)~mask;
	memcpy(raw_ring[index], packet, RAW_PACKET_SIZE);
	*valid_byte |= mask;
}

/*
 * Retransmit queue: filled by ESB event handler when ACK payload carries
 * retransmit requests (RAW_ARQ_MARKER). Up to RAW_RETX_MAX entries.
 * Connection thread drains this before sending new data.
 */
static struct raw_retx_requests raw_retx;

int connection_request_raw_retransmit(uint16_t sequence)
{
	unsigned key = irq_lock();
	int err = -EACCES;
	if (connection_get_data_collection() && !connection_get_data_collection_batch()) {
		err = raw_retx_submit(&raw_retx, sequence);
	}
	irq_unlock(key);
	return err;
}
static bool raw_metadata_sent = false;

/* Metadata and calibration are captured once at collection-session start.
 * Subsequent requests select bytes from this immutable snapshot, so a live
 * calibration update cannot mix generations within one recording. */
static bool raw_metadata_pending = false;
static uint8_t raw_metadata_buf[RAW_PACKET_SIZE];
static atomic_t raw_snapshot_ready;
static int64_t raw_meta_cal_last_ms;
static uint8_t raw_cal_pending_mask;
static uint8_t raw_cal_pending_chunk;
static bool raw_cal_pending;
static struct k_spinlock raw_request_lock;
static uint8_t raw_request_mask;
static uint8_t raw_request_chunk;
static uint16_t raw_request_token;
static bool raw_cal_points_all;
static bool raw_request_token_valid;


#define RAW_META_MASK_BASIC      0x01
#define RAW_META_MASK_ACCEL      0x02
#define RAW_META_MASK_MAG        0x04
#define RAW_META_MASK_GYRO       0x08
#define RAW_META_MASK_TCAL_STATE 0x10
#define RAW_META_MASK_TCAL_POINTS 0x20
#define RAW_META_MASK_ALL        0x3f
static int64_t raw_collection_start_ms;
static bool connection_raw_collection_active(void);
#if CONFIG_SENSOR_USE_MAGNETOMETER
static void connection_align_mag_BAinv_body(float out[4][3], const float in[4][3]);
#endif

struct raw_cal_snapshot {
	float acc_BAinv[4][3];
	float mag_BAinv[4][3];
	float gyro_bias[3];
	float gyro_scale[3];
	uint8_t tcal_flags;
	uint16_t tcal_count;
	float tcal_temp_min;
	float tcal_temp_max;
	uint8_t tcal_apply_mode;
#if CONFIG_SENSOR_USE_TCAL
	struct TempCalPoint tcal_points[TCAL_BUFFER_SIZE];
#endif
};
static struct raw_cal_snapshot raw_cal_snapshot;

#if CONFIG_SENSOR_USE_MAGNETOMETER
static struct k_spinlock latest_mag_lock;
static float latest_mag[3];
static uint32_t latest_mag_session;
static bool latest_mag_valid;
#endif
static atomic_t raw_collection_session;


static void connection_schedule_calibration(uint8_t mask, uint8_t chunk)
{
	if ((mask & RAW_META_MASK_ALL) == 0 || (mask & ~RAW_META_MASK_ALL) != 0) {
		return;
	}
	if (mask & RAW_META_MASK_BASIC) {
		raw_metadata_pending = true;
	}
	raw_cal_pending_mask |= mask & (uint8_t)~RAW_META_MASK_BASIC;
	if (mask & RAW_META_MASK_TCAL_POINTS) {
		raw_cal_points_all = chunk == 255;
		raw_cal_pending_chunk = raw_cal_points_all ? 0 : chunk;
	}
	raw_cal_pending = raw_cal_pending_mask != 0;
}

static void connection_capture_calibration_snapshot(struct raw_cal_snapshot *snapshot)
{
	sensor_imu_calibration_t calibration;
	sensor_calibration_snapshot(&calibration);
	memcpy(snapshot->acc_BAinv, calibration.accel_matrix, sizeof(snapshot->acc_BAinv));
	memcpy(snapshot->gyro_bias, calibration.gyro_bias, sizeof(snapshot->gyro_bias));
	memcpy(snapshot->gyro_scale, retained->gyroSensScale, sizeof(snapshot->gyro_scale));
#if CONFIG_SENSOR_USE_MAGNETOMETER
	float mag_BAinv[4][3];
	magneto_online_snapshot_BAinv(mag_BAinv);
	connection_align_mag_BAinv_body(snapshot->mag_BAinv, mag_BAinv);
#else
	memset(snapshot->mag_BAinv, 0, sizeof(snapshot->mag_BAinv));
#endif
	snapshot->tcal_flags = 0;
	snapshot->tcal_count = 0;
	snapshot->tcal_temp_min = 0.0f;
	snapshot->tcal_temp_max = 0.0f;
	snapshot->tcal_apply_mode = 0;
#if CONFIG_SENSOR_USE_TCAL
	bool enabled;
	sensor_tcal_apply_mode_t mode = sensor_tcal_snapshot(
		&enabled, snapshot->tcal_points, &snapshot->tcal_count);
	if (enabled) snapshot->tcal_flags |= 0x01;
	switch (mode) {
	case SENSOR_TCAL_APPLY_CURVE: snapshot->tcal_flags |= 0x02; break;
	case SENSOR_TCAL_APPLY_ZRO_FALLBACK: snapshot->tcal_flags |= 0x04; break;
	default: break;
	}
	snapshot->tcal_apply_mode = (uint8_t)mode;
	snapshot->tcal_temp_min = (float)CONFIG_SENSOR_POLY_TEMP_MIN;
	snapshot->tcal_temp_max = (float)CONFIG_SENSOR_POLY_TEMP_MAX;
#endif
}

void connection_request_raw_metadata(uint8_t mask, uint8_t chunk, uint16_t token)
{
	if (!connection_raw_collection_active() || mask == 0 || (mask & ~RAW_META_MASK_ALL) != 0) {
		return;
	}
	k_spinlock_key_t key = k_spin_lock(&raw_request_lock);
	if (!raw_request_token_valid || raw_request_token != token) {
		raw_request_token = token;
		raw_request_token_valid = true;
		if ((raw_request_mask & mask & RAW_META_MASK_TCAL_POINTS) != 0
		    && raw_request_chunk != chunk) {
			raw_request_chunk = 255;
		} else if (mask & RAW_META_MASK_TCAL_POINTS) {
			raw_request_chunk = chunk;
		}
		raw_request_mask |= mask;
	}
	k_spin_unlock(&raw_request_lock, key);
	connection_signal_wake();
}

#if CONFIG_SENSOR_USE_MAGNETOMETER
static void connection_align_mag_body(const float in[3], float out[3])
{
	float mx = in[0];
	float my = in[1];
	float mz = in[2];
	float aligned[3] = {SENSOR_MAGNETOMETER_AXES_ALIGNMENT};

	memcpy(out, aligned, sizeof(aligned));
}

static void connection_align_mag_BAinv_body(float out[4][3], const float in[4][3])
{
	float basis[3][3] = {
		{1.0f, 0.0f, 0.0f},
		{0.0f, 1.0f, 0.0f},
		{0.0f, 0.0f, 1.0f},
	};
	float R[3][3];

	for (int col = 0; col < 3; col++) {
		float aligned[3];
		connection_align_mag_body(basis[col], aligned);
		for (int row = 0; row < 3; row++) {
			R[row][col] = aligned[row];
		}
	}

	connection_align_mag_body(in[0], out[0]);

	for (int row = 0; row < 3; row++) {
		for (int col = 0; col < 3; col++) {
			float v = 0.0f;
			for (int i = 0; i < 3; i++) {
				for (int j = 0; j < 3; j++) {
					v += R[row][i] * in[i + 1][j] * R[col][j];
				}
			}
			out[row + 1][col] = v;
		}
	}
}
#endif

static bool connection_raw_collection_active(void)
{
	return connection_get_data_collection() || connection_get_data_collection_batch();
}
#endif

void connection_feedback_maintenance_update(void)
{
	bool active = connection_get_data_collection() || connection_get_data_collection_batch()
		|| sensor_diagnostics_maintenance_active();
#if defined(CONFIG_TDMA_DIAGNOSTICS)
	active = active || radio_capture_user_active();
#endif
	led_maintenance_publish(LED_OWNER_SENSOR, active);
}

#if CONFIG_CONNECTION_RAW_COLLECTION
static void connection_reset_raw_collection(bool reset_arq)
{
	k_msgq_purge(&raw_imu_msgq);
	raw_sequence = 0;
	raw_metadata_sent = false;
	raw_metadata_pending = false;
	raw_meta_cal_last_ms = 0;
	raw_cal_pending_mask = 0;
	raw_cal_pending = false;
	k_spinlock_key_t request_key = k_spin_lock(&raw_request_lock);
	atomic_clear(&raw_snapshot_ready);
	raw_request_mask = 0;
	raw_request_chunk = 0;
	raw_request_token_valid = false;
	k_spin_unlock(&raw_request_lock, request_key);
	raw_collection_start_ms = k_uptime_get();
	atomic_inc(&raw_collection_session);
#if CONFIG_SENSOR_USE_MAGNETOMETER
	k_spinlock_key_t mag_key = k_spin_lock(&latest_mag_lock);
	latest_mag_valid = false;
	k_spin_unlock(&latest_mag_lock, mag_key);
#endif
	if (reset_arq) {
		memset(raw_ring_valid_bits, 0, sizeof(raw_ring_valid_bits));
		unsigned key = irq_lock();
		raw_retx_reset(&raw_retx);
		irq_unlock(key);
	}
}
uint32_t connection_get_raw_collection_session(void)
{
	return (uint32_t)atomic_get(&raw_collection_session);
}

void connection_set_data_collection(bool enable)
{
	bool was_active = connection_get_data_collection();
	if (enable && connection_get_data_collection_batch()) {
		atomic_set(&data_collection_batch_active, 0);
		data_collection_batch_rate_hz = 0;
		sensor_set_batch_collect(false, 0.0f);
		test_mode_set_target_tps(0);
	}
	if (!enable) atomic_set(&data_collection_active, 0);
	if (enable && !was_active) connection_reset_raw_collection(true);
#if CONFIG_SENSOR_USE_MAGNETOMETER
	if (!enable && was_active) {
		k_spinlock_key_t mag_key = k_spin_lock(&latest_mag_lock);
		latest_mag_valid = false;
		k_spin_unlock(&latest_mag_lock, mag_key);
	}
#endif
	if (enable) atomic_set(&data_collection_active, 1);
	LOG_INF("Data collection %s", enable ? "STARTED" : "STOPPED");
	connection_feedback_maintenance_update();
}
#endif

bool connection_get_data_collection(void)
{
#if CONFIG_CONNECTION_RAW_COLLECTION
	return atomic_get(&data_collection_active) != 0;
#else
	return false;
#endif
}

#if CONFIG_CONNECTION_RAW_COLLECTION
int connection_set_data_collection_batch(bool enable, uint16_t rate_hz)
{
	bool was_active = connection_get_data_collection_batch();
	if (enable && was_active) {
		if (data_collection_batch_rate_hz != rate_hz) {
			LOG_WRN("Stop batch collection before changing its rate");
			return -EBUSY;
		}
		/* Same-rate retries must not change the session or sensor accumulator. */
		return 0;
	}
	if (enable && connection_get_data_collection()) {
		connection_set_data_collection(false);
	}
	if (!enable) {
		atomic_set(&data_collection_batch_active, 0);
		data_collection_batch_rate_hz = 0;
		sensor_set_batch_collect(false, 0.0f);
		test_mode_set_target_tps(0);
	} else {
		data_collection_batch_rate_hz = rate_hz;
		if (!was_active) {
			connection_reset_raw_collection(false);
		}
		atomic_set(&data_collection_batch_active, 1);
		sensor_set_batch_collect(true, (float)rate_hz);
		test_mode_set_target_tps(DC_BATCH_FUSION_TPS);
		if (rate_hz == 0) LOG_INF("Batch data collection STARTED at accelerometer ODR");
		else LOG_INF("Batch data collection STARTED at %u Hz", rate_hz);
	}
	if (!enable) {
		LOG_INF("Batch data collection STOPPED");
	}
	connection_feedback_maintenance_update();
	return 0;
}
#endif

bool connection_get_data_collection_batch(void)
{
#if CONFIG_CONNECTION_RAW_COLLECTION
	return atomic_get(&data_collection_batch_active) != 0;
#else
	return false;
#endif
}

uint16_t connection_get_data_collection_batch_rate(void)
{
#if CONFIG_CONNECTION_RAW_COLLECTION
	return data_collection_batch_rate_hz;
#else
	return 0;
#endif
}



#if CONFIG_CONNECTION_RAW_COLLECTION
bool connection_raw_collection_startup_done(void)
{
	return connection_raw_collection_active() && (k_uptime_get() - raw_collection_start_ms >= 5000);
}

void connection_queue_raw_sample(const struct raw_imu_sample *sample)
{
	uint32_t session = (uint32_t)atomic_get(&raw_collection_session);
	/* The raw gyro integrator intentionally continues through warmup; only
	 * producer admission is gated, so the first transmitted sample is seq 0
	 * after five seconds without a backlog burst. */
	if (!connection_raw_collection_active() || !connection_raw_collection_startup_done()) return;
	struct raw_imu_queued entry;
	memcpy(entry.gyr_quat, sample->gyr_quat, sizeof(entry.gyr_quat));
	memcpy(entry.accel, sample->accel, sizeof(entry.accel));
	entry.temp_c = sample->temp_c;
	entry.session = session;
	if (k_msgq_put(&raw_imu_msgq, &entry, K_NO_WAIT) != 0) {
		struct raw_imu_queued discard;
		k_msgq_get(&raw_imu_msgq, &discard, K_NO_WAIT);
		k_msgq_put(&raw_imu_msgq, &entry, K_NO_WAIT);
	}
	connection_signal_wake();
}

#if CONFIG_SENSOR_USE_MAGNETOMETER
void connection_queue_raw_mag(const float mag[3])
{
	if (!connection_raw_collection_active()) {
		return;
	}
	uint32_t session = (uint32_t)atomic_get(&raw_collection_session);

	float aligned[3];
	connection_align_mag_body(mag, aligned);
	k_spinlock_key_t key = k_spin_lock(&latest_mag_lock);
	if (connection_raw_collection_active()
	    && session == (uint32_t)atomic_get(&raw_collection_session)) {
		memcpy(latest_mag, aligned, sizeof(latest_mag));
		latest_mag_session = session;
		latest_mag_valid = true;
	}
	k_spin_unlock(&latest_mag_lock, key);
}
#endif

void connection_send_raw_metadata(
	float gyro_range, float accel_range, float gyro_odr, float accel_odr,
	float mag_odr, uint8_t imu, uint8_t mag, float chip_gyro_hz, float fusion_gyro_hz)
{
	/* The sensor thread publishes one immutable snapshot per session. */
	k_spinlock_key_t key = k_spin_lock(&raw_request_lock);
	if (!connection_raw_collection_active() || atomic_get(&raw_snapshot_ready)) {
		k_spin_unlock(&raw_request_lock, key);
		return;
	}
	uint32_t session = (uint32_t)atomic_get(&raw_collection_session);
	k_spin_unlock(&raw_request_lock, key);

	/* T-Cal may block on its mutex. Never capture with interrupts disabled;
	 * a stop/restart while waiting must not publish into the new session. */
	/* Sensor-owner-only staging keeps the point table off its 2 KiB stack. */
	static struct raw_cal_snapshot snapshot;
	connection_capture_calibration_snapshot(&snapshot);

	key = k_spin_lock(&raw_request_lock);
	if (!connection_raw_collection_active() || atomic_get(&raw_snapshot_ready)
	    || session != (uint32_t)atomic_get(&raw_collection_session)) {
		k_spin_unlock(&raw_request_lock, key);
		return;
	}
	memset(raw_metadata_buf, 0, sizeof(raw_metadata_buf));
	raw_metadata_buf[0] = ESB_RAW_META_TYPE;
	raw_metadata_buf[1] = tracker_id;
	memcpy(&raw_metadata_buf[2], &gyro_range, 4);
	memcpy(&raw_metadata_buf[6], &accel_range, 4);
	memcpy(&raw_metadata_buf[10], &gyro_odr, 4);
	memcpy(&raw_metadata_buf[14], &accel_odr, 4);
	memcpy(&raw_metadata_buf[18], &mag_odr, 4);
	raw_metadata_buf[22] = imu;
	raw_metadata_buf[23] = mag;
	memcpy(&raw_metadata_buf[24], &chip_gyro_hz, 4);
	memcpy(&raw_metadata_buf[28], &fusion_gyro_hz, 4);
	raw_cal_snapshot = snapshot;
	raw_request_mask = RAW_META_MASK_ALL;
	raw_request_chunk = 255;
	atomic_set(&raw_snapshot_ready, 1);
	k_spin_unlock(&raw_request_lock, key);
	connection_signal_wake();
}

static bool connection_send_calibration_mask(uint8_t mask, uint8_t chunk)
{
	uint8_t buf[RAW_PACKET_SIZE] = {0};
	buf[0] = ESB_RAW_CAL_TYPE;
	buf[1] = tracker_id;
	uint8_t subtype_mask = mask & RAW_META_MASK_ALL;
	if (subtype_mask & RAW_META_MASK_ACCEL) {
		buf[2] = RAW_CAL_SUB_ACCEL;
		memcpy(&buf[3], raw_cal_snapshot.acc_BAinv, sizeof(raw_cal_snapshot.acc_BAinv));
		subtype_mask = RAW_META_MASK_ACCEL;
	} else if (subtype_mask & RAW_META_MASK_MAG) {
		buf[2] = RAW_CAL_SUB_MAG;
		memcpy(&buf[3], raw_cal_snapshot.mag_BAinv, sizeof(raw_cal_snapshot.mag_BAinv));
		subtype_mask = RAW_META_MASK_MAG;
	} else if (subtype_mask & RAW_META_MASK_GYRO) {
		buf[2] = RAW_CAL_SUB_GYRO;
		memcpy(&buf[3], raw_cal_snapshot.gyro_bias, sizeof(raw_cal_snapshot.gyro_bias));
		memcpy(&buf[15], raw_cal_snapshot.gyro_scale, sizeof(raw_cal_snapshot.gyro_scale));
		subtype_mask = RAW_META_MASK_GYRO;
	} else if (subtype_mask & RAW_META_MASK_TCAL_STATE) {
		buf[2] = RAW_CAL_SUB_TCAL;
		buf[3] = raw_cal_snapshot.tcal_flags;
		memcpy(&buf[4], &raw_cal_snapshot.tcal_count, 2);
		memcpy(&buf[6], &raw_cal_snapshot.tcal_temp_min, 4);
		memcpy(&buf[10], &raw_cal_snapshot.tcal_temp_max, 4);
		buf[14] = raw_cal_snapshot.tcal_apply_mode;
		subtype_mask = RAW_META_MASK_TCAL_STATE;
	} else if (subtype_mask & RAW_META_MASK_TCAL_POINTS) {
#if CONFIG_SENSOR_USE_TCAL
		uint16_t count = raw_cal_snapshot.tcal_count;
		uint16_t start = chunk == 255 ? 0 : (uint16_t)chunk * 2U;
		if (count == 0 || start >= count) return true;
		uint8_t n = (uint8_t)((count - start) > 2 ? 2 : count - start);
		buf[2] = RAW_CAL_SUB_TCAL_POINTS;
		buf[3] = chunk == 255 ? 0 : chunk;
		memcpy(&buf[4], &count, 2);
		buf[6] = n;
		memcpy(&buf[7], &raw_cal_snapshot.tcal_points[start], (size_t)n * sizeof(struct TempCalPoint));
#else
		buf[2] = RAW_CAL_SUB_TCAL_POINTS;
		buf[3] = 0;
		buf[4] = 0;
		buf[5] = 0;
		buf[6] = 0;
#endif
		subtype_mask = RAW_META_MASK_TCAL_POINTS;
	} else {
		return true;
	}
	if (esb_write(buf, false, RAW_PACKET_SIZE) != 0) return false;
	return true;
}

static bool connection_process_calibration_requests(void)
{
	if (!raw_cal_pending) {
		return false;
	}
	uint8_t selected = raw_cal_pending_mask;
	if (selected == 0) {
		raw_cal_pending = false;
		return false;
	}
	/* Ascending bits send state before its point blocks. */
	uint8_t subtype = selected & (uint8_t)(0U - selected);
	if (!connection_send_calibration_mask(subtype, raw_cal_pending_chunk)) {
		return false;
	}
	if (subtype == RAW_META_MASK_TCAL_POINTS && raw_cal_points_all
	    && (uint16_t)(raw_cal_pending_chunk + 1U) * 2U < raw_cal_snapshot.tcal_count) {
		raw_cal_pending_chunk++;
	} else {
		raw_cal_pending_mask &= (uint8_t)~subtype;
		if (subtype == RAW_META_MASK_TCAL_POINTS) {
			raw_cal_points_all = false;
		}
	}
	raw_cal_pending = raw_cal_pending_mask != 0;
	return true;
}

bool connection_process_raw_data(void)
{
	if (!connection_raw_collection_active() || !atomic_get(&raw_snapshot_ready)) {
		return false;
	}
	if (!raw_metadata_pending && !raw_cal_pending) {
		k_spinlock_key_t key = k_spin_lock(&raw_request_lock);
		uint8_t mask = raw_request_mask;
		uint8_t chunk = raw_request_chunk;
		raw_request_mask = 0;
		k_spin_unlock(&raw_request_lock, key);
		if (mask) {
			connection_schedule_calibration(mask, chunk);
		}
	}

	/* Priority 1: Process retransmit requests from ARQ ACK payloads */
	uint16_t retx_seq = 0;
	bool have_retx = false;
	if (!connection_get_data_collection_batch()) {
		unsigned irq_key = irq_lock();
		have_retx = raw_retx_take(&raw_retx, &retx_seq);
		irq_unlock(irq_key);
	}
	if (have_retx) {
		uint8_t *packet = raw_ring_get(retx_seq);
		if (packet != NULL) {
			/* Retransmit from ring buffer */
			int err = esb_write(packet, false, RAW_PACKET_SIZE);
			if (err != 0) {
				k_msleep(1);
			}
		}
		return true;
	}

	/* Priority 2: metadata and stable calibration requests. Admission failures
	 * leave the exact packet selected and are retried after the pacing interval. */
	if (raw_metadata_pending || raw_cal_pending) {
		int64_t now = k_uptime_get();
		int64_t drip_ms = connection_raw_collection_startup_done() ? 200 : 50;
		if (now - raw_meta_cal_last_ms >= drip_ms) {
			bool sent;
			if (raw_metadata_pending) {
				sent = esb_write(raw_metadata_buf, false, RAW_PACKET_SIZE) == 0;
				if (sent) { raw_metadata_pending = false; raw_metadata_sent = true; }
			} else {
				sent = connection_process_calibration_requests();
			}
			raw_meta_cal_last_ms = now;
			if (sent) return true;
			k_msleep(1);
		}
	}

	/* Wait for metadata before sending data */
	/* Metadata may be queued immediately, but raw samples are not admitted
	 * until the complete five-second startup window has elapsed. */
	if (!connection_raw_collection_startup_done()) return false;
	if (!raw_metadata_sent) return false;
	/* Priority 3: Send new IMU sample */
	struct raw_imu_queued sample;
	if (k_msgq_get(&raw_imu_msgq, &sample, K_NO_WAIT) == 0) {
		/* A collection reset purges the queue, but a producer can be
		 * preempted between its active check and k_msgq_put(). Reject such
		 * a stale sample instead of leaking it into the new session. */
		if (sample.session != (uint32_t)atomic_get(&raw_collection_session)) {
			return true;
		}

		uint8_t buf[RAW_PACKET_SIZE];
		memset(buf, 0, sizeof(buf));

		buf[0] = ESB_RAW_IMU_QUAT_TYPE;
		buf[1] = tracker_id;
		uint16_t seq = raw_sequence++;
		sys_put_be16(seq, &buf[2]);

		/* GyrQuat float × 4 (w, x, y, z) */
		memcpy(&buf[4], &sample.gyr_quat[0], 4);
		memcpy(&buf[8], &sample.gyr_quat[1], 4);
		memcpy(&buf[12], &sample.gyr_quat[2], 4);
		memcpy(&buf[16], &sample.gyr_quat[3], 4);
		/* Accel float × 3 */
		memcpy(&buf[20], &sample.accel[0], 4);
		memcpy(&buf[24], &sample.accel[1], 4);
		memcpy(&buf[28], &sample.accel[2], 4);
#if CONFIG_SENSOR_USE_MAGNETOMETER
		uint8_t flags = 0;
		float mag_snap[3] = {0};
		bool mag_ok = false;
		{
			k_spinlock_key_t key = k_spin_lock(&latest_mag_lock);
			if (latest_mag_valid && latest_mag_session == (uint32_t)atomic_get(&raw_collection_session)) {
				memcpy(mag_snap, latest_mag, sizeof(mag_snap));
				mag_ok = true;
			}
			latest_mag_valid = false;
			k_spin_unlock(&latest_mag_lock, key);
		}
		if (mag_ok) {
			memcpy(&buf[32], &mag_snap[0], 4);
			memcpy(&buf[36], &mag_snap[1], 4);
			memcpy(&buf[40], &mag_snap[2], 4);
			flags |= 0x01;
		}
		buf[44] = flags;
#endif
		memcpy(&buf[45], &sample.temp_c, sizeof(sample.temp_c));

		/* Only reliable single-target collection retains ARQ history. */
		if (!connection_get_data_collection_batch()) {
			raw_ring_store(buf);
		}

		int err = esb_write(buf, false, RAW_PACKET_SIZE);
		if (err != 0) {
			/* Batch mode intentionally drops FIFO/admission failures; all
			 * failed sends still yield before the next queued sample. */
			k_msleep(1);
		}
		return true;
	}

	return false;
}
#endif

/* Exact test-mode rate schedule in local monotonic microseconds. TDMA still
 * owns slot admission; this schedule only selects which slot opportunities
 * carry a test packet. Fractional microseconds are accumulated so arbitrary
 * TPS values have no integer-ms bias. */
static struct {
	uint64_t next_due_us;
	uint32_t remainder;
	uint16_t tps;
#if CONFIG_SENSOR_USE_MAGNETOMETER
	bool mag_turn;
#endif
} test_rate_schedule;


static void test_rate_schedule_sync(uint64_t now_us)
{
	uint16_t tps = test_mode_effective_tps();
	if (tps == 0) {
		memset(&test_rate_schedule, 0, sizeof(test_rate_schedule));
		return;
	}
#if CONFIG_SENSOR_USE_MAGNETOMETER
	if (test_rate_schedule.tps == 0) {
		test_rate_schedule.mag_turn = false;
	}
#endif
	if (test_rate_schedule.tps != tps || test_rate_schedule.next_due_us == 0
		|| test_rate_schedule.next_due_us + 1000000ULL < now_us) {
		test_rate_schedule.tps = tps;
		test_rate_schedule.next_due_us = now_us;
		test_rate_schedule.remainder = 0;
	}
}

static void test_rate_advance(uint64_t now_us)
{
	uint16_t tps = test_rate_schedule.tps;
	if (tps == 0) {
		return;
	}
	do {
		test_rate_schedule.next_due_us += 1000000U / tps;
		test_rate_schedule.remainder += 1000000U % tps;
		if (test_rate_schedule.remainder >= tps) {
			test_rate_schedule.next_due_us++;
			test_rate_schedule.remainder -= tps;
		}
	} while (test_rate_schedule.next_due_us <= now_us);
}

/* The BL702 tracker has one radio output. HID conversion runs on the receiver. */
static void connection_signal_wake(void)
{
	connection_tracker_event_wake();
}
void connection_tracker_event_wake(void)
{
	TaskHandle_t task = connection_thread_id->handle;
	if (!task) return;
#if ZC_PATH_DIAG
	unsigned long irq = zc_atomic_lock();
	zc_path_stats.wakes++;
	zc_atomic_unlock(irq);
#endif
	zc_notify_give(task);
}

static void connection_wait_ms(uint32_t ms)
{
	/* Notification slot zero is shared with zc_slot_wait. Take once, at the
	 * actual blocking point, so a wake between inspection and sleep sticks. */
	(void)ulTaskNotifyTake(pdTRUE, MAX(1, pdMS_TO_TICKS(ms)));
}

static uint32_t last_sent[SUB_PACKET_RUNTIME + 1];
/* Return milliseconds until due; unsigned elapsed survives the ms wrap. */
static uint32_t delay_for(unsigned type, uint32_t now, uint8_t pending)
{
	unsigned interval;
	switch (type) {
	case SUB_PACKET_INFO:
		return sensor_ids_set ? info_delay(&info, now) : UINT32_MAX;
#if (defined(CONFIG_SENSOR_USE_MAGNETOMETER) && CONFIG_SENSOR_USE_MAGNETOMETER)
	case SUB_PACKET_QUAT_MAG:
		if (!latest_pose.have_qa || !(pending & SENSOR_STREAM_M)) return UINT32_MAX;
		interval = 100;
		break;
#endif
	case SUB_PACKET_STATUS:
	case SUB_PACKET_RUNTIME:
		interval = 1000;
		break;
	default: return UINT32_MAX;
	}
	uint32_t elapsed = now - last_sent[type];
	return elapsed >= interval ? 0 : interval - elapsed;
}
static const uint8_t optional_order[] = {
#if (defined(CONFIG_SENSOR_USE_MAGNETOMETER) && CONFIG_SENSOR_USE_MAGNETOMETER)
	SUB_PACKET_QUAT_MAG,
#endif
	SUB_PACKET_STATUS, SUB_PACKET_RUNTIME, SUB_PACKET_INFO
};

static uint8_t append_record(struct pose_frame *f, unsigned type, const sensor_data_capture_t *s)
{
	const struct sub_packet_desc *d = &sub_packet_table[type];
	uint8_t *dst = pose_append(f, type, d->data_len);
	if (!dst) return 0;
	d->fill(dst, s);
	return BIT(type);
}

static __attribute__((noinline)) void connection_pose_pass(uint32_t ping_at_ms)
{
	if (atomic_get(&info_restart)) {
		atomic_clear(&info_restart);
		info.burst = INFO_BURST_COUNT;
	}
	uint64_t us = zc_time_us();
	uint32_t now = us / 1000;
	/* This byte is a hint only. Sample values and receipts are never read
	 * piecemeal. The producer notifies when a stream first becomes dirty. */
	uint8_t pending = latest_pose.pending;
	bool test = test_mode_get() && latest_pose.have_qa;
	test_armed = test;
	if (test) test_rate_schedule_sync(us);
	else test_rate_schedule.tps = 0;
	bool motion = test ? us >= test_rate_schedule.next_due_us : (pending & SENSOR_STREAM_QA) != 0;
	uint32_t ed = (!test || motion) ? tracker_events_deadline(now) : UINT32_MAX;
	uint32_t delay = 100; /* service search and watchdog even on a quiet link */
	if (!test) {
		for (unsigned i = 0; i < ARRAY_SIZE(optional_order); i++) {
			uint32_t d = delay_for(optional_order[i], now, pending);
			if (d < delay) delay = d;
		}
		if (ed != UINT32_MAX) {
			int32_t d = ed - now;
			delay = MIN(delay, (uint32_t)MAX(0, d));
		}
	}
	uint8_t status[16];
	uint8_t ota_n = zc_ota_frame(status); /* STATUS or a FW_INFO chunk, always <= 17 B */
	bool ota = ota_n != 0;
	if (!ota && esb_ota_is_active()) {
		connection_wait_ms(5);
		return;
	}
	bool serial = !test && !ota && zc_serial_pending();
	if (!ota && !motion && delay && !serial) {
		int32_t d = ping_at_ms - now;
		uint32_t ping = MAX(0, d);
		if (ping) {
			uint32_t wait_us = MIN(delay, ping) * 1000;
			if (test) wait_us = MIN(wait_us, test_rate_schedule.next_due_us - us);
			const unsigned tick_us = 1000000U / configTICK_RATE_HZ;
			(void)ulTaskNotifyTake(pdTRUE, (wait_us + tick_us - 1) / tick_us);
		}
		return;
	}

	/* Runtime estimation may read storage. Event selection scans the queue.
	 * Do both before planning; an unused event consumes no repeat. */
	bool runtime_ready = !ota && delay_for(SUB_PACKET_RUNTIME, now, pending) <= 10;
	if (runtime_ready) prepared_runtime_us = k_ticks_to_us_floor64(sys_get_battery_remaining_time_estimate());
	struct tracker_event_tx e;
	bool event = !ota && ed != UINT32_MAX && (int32_t)(now - ed) >= 0 && tracker_events_select(now, tracker_id, &e);
	/* A new stream can arrive during the wait: ask for the largest composite. */
	struct zc_tx_plan p;
	uint32_t retry_ms = 5; /* No usable schedule yet. Notifications can wake earlier. */
	uint8_t requested = ota ? ota_n : ZC_BODY_MAX;
	if (zc_tx_plan(requested, &p) || !p.cap || p.cap > requested) goto defer;
	retry_ms = 1;
#if ZC_PATH_DIAG
	path_plan(&p);
#endif
	sensor_data_capture_t s;
	int err = pose_wait_capture(&p, &latest_pose, ota ? NULL : &s);
	if (err == -EAGAIN) return; /* producer or control wake: recheck first */
	if (err) goto defer;
	if (ota) {
		if (p.cap < ota_n || zc_tx_submit(&p, status, ota_n)) goto defer;
#if ZC_PATH_DIAG
		planned_not_sent = false;
#endif
		zc_ota_frame_sent(ota_n);
		return;
	}
#if ZC_PATH_DIAG
	uint32_t pack_start = path_cycles();
#endif
	now = k_uptime_get_32();
	struct pose_frame f;
	f.cap = p.cap;
	f.used = 3;
	f.count = 0;
	uint8_t records = 0;
	motion = test || (s.pending & SENSOR_STREAM_QA);
	unsigned primary = SUB_PACKET_QUAT_ACCEL;
	if (motion) {
		if (!s.precise && delay_for(SUB_PACKET_INFO, now, s.pending) <= 10)
			primary = SUB_PACKET_COMPACT_QUAT;
#if (defined(CONFIG_SENSOR_USE_MAGNETOMETER) && CONFIG_SENSOR_USE_MAGNETOMETER)
		if (test && delay_for(SUB_PACKET_QUAT_MAG, now, s.pending) <= 10 &&
		    (!(s.pending & SENSOR_STREAM_QA) || test_rate_schedule.mag_turn))
			primary = SUB_PACKET_QUAT_MAG;
#endif
		records = append_record(&f, primary, &s);
	}
	for (unsigned i = 0; i < ARRAY_SIZE(optional_order); i++) {
		unsigned type = optional_order[i];
		if (type == SUB_PACKET_RUNTIME && !runtime_ready) continue;
		if ((test && type == SUB_PACKET_QUAT_MAG) || (records & BIT(type))) continue;
		if (delay_for(type, now, s.pending) <= (f.count ? 10 : 0))
			records |= append_record(&f, type, &s);
	}
	event = event && (f.count ? f.used + 17 <= p.cap : p.cap >= sizeof(e.packet));
	/* Last in priority. Only use space left after the actual pose snapshot
	 * and all due records. Never consume a pose sequence for console-only data. */
	uint8_t serial_packet[2+ZC_SERIAL_RECORD] = {ZC_SERIAL_DATA, tracker_id};
	serial = serial && !event && (f.count ? f.used + ZC_SERIAL_RECORD + 2 <= p.cap :
	                              p.cap >= sizeof(serial_packet)) && zc_serial_record(serial_packet+2);
	uint8_t *body = f.data, n;
	if (serial && !f.count) {
		body = serial_packet;
		n = sizeof(serial_packet);
	} else if (event && !f.count) {
		body = e.packet;
		n = sizeof(e.packet);
	} else {
		if (serial) memcpy(pose_append(&f, ZC_SERIAL_DATA, ZC_SERIAL_RECORD), serial_packet+2, ZC_SERIAL_RECORD);
		if (event) memcpy(pose_append(&f, TRACKER_EVENT_ESB_TYPE, 15), e.packet + 2, 15);
		n = pose_finish(&f, tracker_id, packet_sequence, &body);
	}
#if ZC_PATH_DIAG
	zc_path_stats.pack_cycles += path_cycles() - pack_start;
#endif
	if (!n) goto defer;
	uint8_t streams = records & (BIT(SUB_PACKET_QUAT_ACCEL) | BIT(SUB_PACKET_COMPACT_QUAT)) ? SENSOR_STREAM_QA : 0;
	if (records & BIT(SUB_PACKET_QUAT_MAG)) streams |= SENSOR_STREAM_M;
	err = pose_submit_frame(&p, body, n, &latest_pose, &s, streams);
#if ZC_PATH_DIAG
	uint32_t launch_us = zc_time_us();
#endif
	now = k_uptime_get_32();
	if (event) tracker_events_complete(e.token, err == 0, now);
	if (serial && !err) zc_serial_sent(serial_packet+2);
	if (err) goto defer;
#if ZC_PATH_DIAG
	planned_not_sent = false;
#endif
	if (!records) return; /* standalone event has its own sequence */
	packet_sequence++;
#ifdef ZC_BOARD_BL702S
	if (streams & SENSOR_STREAM_QA) {
		if (s.pending & SENSOR_STREAM_QA) new_poses++;
		else repeated_poses++;
	}
#endif
	for (unsigned i = 0; i < ARRAY_SIZE(optional_order); i++) {
		unsigned type = optional_order[i];
		if (!(records & BIT(type))) continue;
		if (type == SUB_PACKET_INFO) info_sent(&info, now);
		else last_sent[type] = now;
	}
#if ZC_PATH_DIAG
	if (streams) {
		for (unsigned bit = SENSOR_STREAM_QA; bit <= SENSOR_STREAM_M; bit <<= 1) {
			if (!(streams & bit)) continue;
			if (s.pending & bit) zc_path_stats.unique++;
			else zc_path_stats.repeats++;
		}
		uint32_t age = launch_us - ((streams & SENSOR_STREAM_QA) ? s.qa_us : s.m_us);
		zc_path_stats.age_us = age;
		if (age > zc_path_stats.max_age_us) zc_path_stats.max_age_us = age;
	}
#endif
	if (test && (records & BIT(primary))) {
#if CONFIG_SENSOR_USE_MAGNETOMETER
		test_rate_schedule.mag_turn = primary != SUB_PACKET_QUAT_MAG;
#endif
		test_rate_advance(zc_time_us());
	}
	return;
defer:
	connection_wait_ms(retry_ms);
}

static bool connection_service_ping(int64_t now, uint32_t *next_ms)
{
	/* Synchronized operation derives the next PING directly from server
	 * frame time. The deterministic interval is always <=1 second and the
	 * following physical slot is reserved by every tracker. Startup and
	 * receiver-reset recovery retain the immediate unslotted path. */
	uint32_t effective_ping_interval_ms = get_ping_interval_ms();
	uint32_t ping_deadline = (uint32_t)atomic_get(&next_ping_deadline_ms);
	bool force_resync = atomic_cas(&ping_resync_requested, 1, 0);
	uint32_t ping_window_delay_ms = 0;
	bool guarded_schedule = !force_resync && tdma_ping_wake_delay_ms(&ping_window_delay_ms);
	if (guarded_schedule) {
		ping_deadline = (uint32_t)now + ping_window_delay_ms;
		ping_aligned_interval_ms = effective_ping_interval_ms;
		atomic_set(&ping_server_phase_aligned, 1);
	} else if (!force_resync) {
		if (ping_aligned_interval_ms != effective_ping_interval_ms) {
			atomic_set(&ping_server_phase_aligned, 0);
		}
		if (!atomic_get(&ping_server_phase_aligned)) {
			uint32_t phase_delay_ms = ping_server_phase_delay_ms(effective_ping_interval_ms);
			if (phase_delay_ms > 0) {
				ping_deadline = (uint32_t)now + phase_delay_ms;
				atomic_set(&next_ping_deadline_ms, (atomic_val_t)ping_deadline);
				ping_aligned_interval_ms = effective_ping_interval_ms;
				atomic_set(&ping_server_phase_aligned, 1);
			}
		}
	}

	bool ping_due = force_resync
		|| (guarded_schedule ? ping_window_delay_ms == 0
			: (int32_t)((uint32_t)now - ping_deadline) >= 0);
	if (ping_due) {
		uint8_t ping[ESB_PING_LEN] = {0};
		ping[0] = ESB_PING_TYPE;
		ping[1] = connection_get_id();
		ping[7] = esb_get_ping_ack_flag();
		esb_get_ping_request_data(&ping[8]);
		int err = esb_write_ping(ping, force_resync);
		if (err == -EAGAIN) {
			/* Without a schedule wait 1 ms: a busy radio must not spin this
			 * thread. Inside an open window retry at once; it closes within 6 ticks. */
			uint32_t retry_delay_ms = 1;
			(void)tdma_ping_wake_delay_ms(&retry_delay_ms);
			atomic_set(&next_ping_deadline_ms, (atomic_val_t)((uint32_t)now + retry_delay_ms));
			return true;
		}
		atomic_inc(&ping_sched_stats.due);
		atomic_inc(&ping_sched_stats.attempts);
		ping_stats_attempt((uint32_t)now);
		if (!guarded_schedule) {
			ping_deadline = ping_next_periodic_deadline(
				ping_deadline, (uint32_t)now, effective_ping_interval_ms
			);
			atomic_set(&next_ping_deadline_ms, (atomic_val_t)ping_deadline);
		}
		if (err == 0) {
			atomic_inc(&ping_sched_stats.queue_ok);
		} else {
			atomic_inc(&ping_sched_stats.queue_fail);
			atomic_inc(&ping_sched_stats.retry_deferred);
			atomic_set(&ping_server_phase_aligned, 0);
			uint32_t retry_delay_ms = PING_QUEUE_RETRY_MS;
			if (guarded_schedule) {
				(void)tdma_ping_wake_delay_ms(&retry_delay_ms);
			}
			atomic_set(&next_ping_deadline_ms, (atomic_val_t)((uint32_t)now + retry_delay_ms));
		}
		return true;
	}
	*next_ms = ping_deadline;
	return false;
}

static void connection_thread(void)
{
	atomic_set(
		&next_ping_deadline_ms,
		(atomic_val_t)(k_uptime_get_32() + ping_phase_ms(PING_INTERVAL_MS))
	);

	uint32_t next_led_ms = 0;
	for (;; zc_wd_check(ZW_CONN)) {
		/* Recovery must progress even without transport or while PING/search
		 * paths keep bypassing the OTA polling branch. It may sleep, so sample
		 * scheduler time only after servicing it. */
		esb_process_ota_rx_queue();
		esb_ota_service();
		int64_t now = k_uptime_get();

		bool radio_ready = esb_ready();
		if ((int32_t)((uint32_t)now - next_led_ms) >= 0) {
			next_led_ms = (uint32_t)now + 100;
			struct led_connection_facts led_facts = {0};
			esb_led_connection_facts(&led_facts);
			led_facts.output_ready = sensor_output_ready();
			led_connection_publish(&led_facts);
			connection_feedback_maintenance_update();
		}

		/* Adaptive PING interval based on connection health */
		if (get_status(SYS_STATUS_CONNECTION_ERROR)) {
			info.burst = INFO_BURST_COUNT;
			ping_interval_ms = 1450;
		} else {
			ping_interval_ms = PING_INTERVAL_MS;
		}

#if CONFIG_CONNECTION_RAW_COLLECTION
		/* Collection lifetime is independent of transport admission: channel
		 * search, PING retries and OTA can all bypass the sending path. */
		if (get_status(SYS_STATUS_CONNECTION_ERROR)) {
			if (connection_raw_collection_active()) {
				if (dc_conn_error_start == 0) {
					dc_conn_error_start = now;
				} else if (now - dc_conn_error_start > 60000) {
					connection_set_data_collection(false);
					connection_set_data_collection_batch(false, 0);
					test_mode_set(false);
					dc_conn_error_start = 0;
					LOG_WRN("Data collection auto-stopped (connection error for 60s)");
				}
			}
		} else {
			dc_conn_error_start = 0;
		}
#endif

		if (!radio_ready) {
			info.burst = INFO_BURST_COUNT;
			connection_wait_ms(100);
			continue;
		}

		if (esb_channel_search_poll(false)) {
			info.burst = INFO_BURST_COUNT;
			connection_wait_ms(5);
			continue;
		}
#if defined(CONFIG_TDMA_DIAGNOSTICS)
		radio_capture_process();
#endif

		uint32_t ping_at_ms;
		if (connection_service_ping(now, &ping_at_ms)) continue;
		if (get_status(SYS_STATUS_CONNECTION_ERROR)) {
			connection_wait_ms(100);
			continue;
		}
#if (defined(CONFIG_CONNECTION_RAW_COLLECTION) && CONFIG_CONNECTION_RAW_COLLECTION)
		if (connection_raw_collection_active() && connection_process_raw_data()) continue;
#endif
		connection_pose_pass(ping_at_ms);
	}
}
