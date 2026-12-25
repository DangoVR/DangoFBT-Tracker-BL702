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
#include "sensor/calibration/calibration.h"
#include "sensor/calibration/tcal_heated.h"
#include "sensor/sensor.h"
#include "system/system.h"
#include "system/battery_tracker.h"
#include "system/test_mode.h"
#include "system/watchdog.h"
#include "system/wom_timeout.h"
#include "system/esb_ota.h"
#include "connection.h"
#include "tracker_events.h"
#include "zephyr/sys/byteorder.h"
#include "zephyr/sys/time_units.h"

#include <zephyr/drivers/clock_control/nrf_clock_control.h>
#include <hal/nrf_clock.h>
#include <nrfx_power.h>
#include <zephyr/sys/crc.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/reboot.h>

#include <stdlib.h>
#include "esb.h"
#include "network_ticks.h"
#include "tdma.h"
#include "zc_wire.h"
#include "zc_serial.h"
#include "zc_link.h"
#include "zc_slot.h"
#include "zc_watchdog.h"
/* BL702-PORT: set once the OTA handoff owns the stopped radio. */
static bool handoff_stopped;
#if defined(CONFIG_TDMA_DIAGNOSTICS)
#include "radio_capture.h"
#endif
#include "channel_control.h"
#include "system/clock_control.h"

uint8_t last_reset = 0;
bool esb_state = false;
uint16_t led_clock = 0;
uint32_t led_clock_offset = 0;

int64_t connection_error_start_time = 0;
static bool shutdown_requested = false;
static bool pair_ack_pending = false; // True once step 1 is sent and we expect a receiver response

static struct esb_payload rx_payload;
static struct esb_payload tx_payload_pair = ESB_CREATE_PAYLOAD(0, 0, 0, 0, 0, 0, 0, 0, 0);

static uint8_t paired_addr[8] = {0};

/* ---------------------------------------------------------------------------
 * ESB connection state machine.
 *
 * Explicit state replaces the implicit esb_paired/ping_failures matrix so
 * pairing, connection, and error recovery transitions are visible in one
 * place. Radio/data readiness is unchanged: esb_ready() == PAIRED.
 *
 *   PAIRING    - pairing burst to discovery address (entered on boot if
 *                unpaired, or via esb_reset_pair/remote clear)
 *   PAIRED     - paired address active, normal operation
 *   RECOVERING - ping loss detected; ping counter keeps accumulating
 *                failures for the shutdown watchdog, while the flag
 *                gates repeated recovery bursts from esb_thread
 * ------------------------------------------------------------------------- */
typedef enum {
	ESB_ST_PAIRING,
	ESB_ST_PAIRED,
	ESB_ST_RECOVERING,
} esb_conn_state_t;

static esb_conn_state_t esb_conn_state = ESB_ST_PAIRING;

static bool esb_initialized = false;

/* Preferred ESB channels: even channels outside WiFi/BT-heavy spectrum
 * (upstream channel plan). */
static const uint8_t __maybe_unused ESB_ALLOWED_CHANNELS[] = {
	0, 2, 52, 72, 74, 76, 78, 82, 84, 86, 88, 50, 24, 48,
	70, 68, 46, 44, 20, 54, 56, 28, 30,
	6, 8, 10, 12, 14, 16, 18, 32, 34,
	36, 38, 40, 42, 58, 60, 62, 64, 66,
};
#define ESB_ALLOWED_CHANNELS_COUNT ARRAY_SIZE(ESB_ALLOWED_CHANNELS)

/* Shared producer/lifecycle admission; recursive for owner-driven probes. */
static K_MUTEX_DEFINE(esb_radio_lock);
static uint8_t radio_channel;
static uint32_t own_pong_time;
static bool own_pong_seen;
static bool pairing_search_active;
static bool radio_user_disabled;
static uint32_t pairing_request;
static uint32_t radio_session_generation;
static uint8_t search_home;
static uint8_t search_index;
static bool channel_search;
static bool channel_wait_normal;
static atomic_t channel_found;
static atomic_t channel_heard;
static int64_t search_deadline;
static int64_t search_probe_at;
static atomic_t channel_redirect_pending;
static uint8_t channel_redirect;
static bool channel_confirmed;
static bool ping_channel_confirm_sent;
static bool pair_provisional;
static struct led_token pair_feedback;
static int64_t pair_confirm_deadline;

/* Blind search visits all 51 even channels; an explicit odd home stays first. */
static uint8_t channel_candidate_count(uint8_t home)
{
	return 51 + (home & 1);
}

static uint8_t channel_candidate(uint8_t home, unsigned index)
{
	if (index == 0) {
		return home;
	}
	for (unsigned i = 0; i < ESB_ALLOWED_CHANNELS_COUNT; ++i) {
		uint8_t ch = ESB_ALLOWED_CHANNELS[i];
		if (ch != home && --index == 0) {
			return ch;
		}
	}
	for (unsigned ch = 0; ch <= 100; ch += 2) {
		bool preferred = ch == home;
		for (unsigned i = 0; i < ESB_ALLOWED_CHANNELS_COUNT; ++i) {
			preferred |= ESB_ALLOWED_CHANNELS[i] == ch;
		}
		if (!preferred && --index == 0) {
			return ch;
		}
	}
	return home;
}
#define TX_ERROR_THRESHOLD 300
#define RADIO_RETRANSMIT_DELAY CONFIG_RADIO_RETRANSMIT_DELAY
#define RADIO_RF_CHANNEL CONFIG_RADIO_RF_CHANNEL

#if defined(CONFIG_CONNECTION_ENABLE_ACK)
#define CONNECTION_ENABLE_ACK true
#else
#define CONNECTION_ENABLE_ACK false
#endif

// Require N consecutive successful ACK probes before clearing connection error
#ifndef PING_RECOVERY_THRESHOLD
#define PING_RECOVERY_THRESHOLD 1
#endif

/* Keep recovery probes comfortably inside the receiver membership timeout.
 * Long exponential backoff created a feedback loop after receiver reboot:
 * ~10 s PING cadence versus a 5 s active timeout repeatedly removed slots. */
#define PING_BACKOFF_LVL1_THRESHOLD 2
#define PING_BACKOFF_LVL1_MS        500

LOG_MODULE_REGISTER(esb_event, LOG_LEVEL_INF);

static void esb_thread(void);
K_THREAD_DEFINE(esb_thread_id, 1536, esb_thread, NULL, NULL, NULL, ESB_THREAD_PRIORITY, 0, 0);
static uint32_t ping_success_streak = 0; // consecutive success counter
static bool ping_pending = false;
static bool ping_failed = false;

static uint32_t ping_failures = 0;
static uint32_t ping_ctr_sent = 0;
static uint8_t ping_counter = 0;
static int64_t ping_send_time = 0;


static uint8_t received_remote_command = ESB_PONG_FLAG_NORMAL;
static uint8_t acked_remote_command = ESB_PONG_FLAG_NORMAL;
static bool remote_command_rejected;
static uint32_t remote_command_generation;
static uint32_t executing_shutdown_generation;
static uint32_t shutdown_feedback_generation, shutdown_feedback_request;
static uint32_t shutdown_accepted_event, shutdown_terminal_event;
static uint16_t acked_test_rate_tps = 0; // TEST_MODE_ON payload at ack time
static uint16_t executing_test_rate_tps = 0; // Snapshot for the in-flight TEST_MODE_ON execution
static int64_t remote_command_receive_time = 0;
static uint32_t received_channel_value = 0; // Store channel value from PONG data[8-11]
static uint32_t executing_channel_value;
static uint32_t received_test_rate_tps = 0; // Optional target TPS riding on TEST_MODE_ON (data[8-9])
#if CONFIG_CONNECTION_RAW_COLLECTION
static uint8_t received_batch_rate_hz;
static uint8_t acked_batch_rate_hz;
static uint8_t executing_batch_rate_hz;
static uint8_t received_metadata_mask;
static uint8_t received_metadata_chunk;
static uint16_t received_metadata_token;
static bool metadata_echo_pending;
#endif
static uint8_t received_sens_auto_axis;
static uint16_t received_sens_auto_revolutions;
static float received_sens_data[3] = {0};

/* Cache a completed transaction until its admitted response is consumed.
 * NORMAL and detected receiver restarts retire the receiver's token epoch. */
static struct {
	uint16_t minutes, token;
	uint16_t cached_minutes, cached_token, result;
	uint16_t sent_token;
	uint8_t result_flag, sent_flag;
	bool requested, cached, response_pending;
	uint32_t generation;
} wom_command;

static void esb_wom_reset(void)
{
	unsigned key = irq_lock();
	uint32_t generation = wom_command.generation + 1;
	memset(&wom_command, 0, sizeof(wom_command));
	wom_command.generation = generation;
	irq_unlock(key);
}

static void esb_wom_receive(uint16_t minutes, uint16_t token)
{
	/* Local changes invalidate successful readbacks, but CLEAR and ENTER
	 * acknowledge completed actions and must never rerun on a duplicate.
	 * The getter is atomic; persistence and power admission stay deferred. */
	if (wom_command.cached && minutes == wom_command.cached_minutes
	    && token == wom_command.cached_token
	    && (wom_command.result_flag == ESB_PING_FLAG_WOM_ERROR
	        || minutes == ESB_WOM_TIMEOUT_CLEAR || minutes == ESB_WOM_ENTER
	        || wom_timeout_get_minutes() == wom_command.result)) {
		wom_command.response_pending = true;
		return;
	}
	if (wom_command.requested && minutes == wom_command.minutes
	    && token == wom_command.token) {
		return;
	}
	wom_command.minutes = minutes;
	wom_command.token = token;
	wom_command.requested = true;
	wom_command.response_pending = false;
	wom_command.sent_token = 0;
	wom_command.sent_flag = ESB_PONG_FLAG_NORMAL;
	++wom_command.generation;
}

static void esb_wom_process(void)
{
	unsigned key = irq_lock();
	if (!wom_command.requested || (!channel_confirmed)
	    || atomic_get(&channel_redirect_pending)) {
		irq_unlock(key);
		return;
	}
	uint16_t minutes = wom_command.minutes;
	uint16_t token = wom_command.token;
	uint32_t generation = wom_command.generation;
	irq_unlock(key);

	/* Persistence and power admission run only in the radio owner, IRQs on. */
	bool clear = minutes == ESB_WOM_TIMEOUT_CLEAR;
	bool enter = minutes == ESB_WOM_ENTER;
	int err = token == 0 || (!clear && !enter && minutes > 35791) ? -EINVAL
		: enter ? sys_request_WOM_now()
		: clear ? wom_timeout_set_minutes(0)
		: minutes == 0 ? 0 : wom_timeout_set_minutes(minutes);
	uint16_t result = err ? (uint16_t)-err
		: enter ? ESB_WOM_ENTER : clear ? 0 : minutes ? minutes : wom_timeout_get_minutes();
	if (!err && !clear && !enter && result == 0) {
		err = -ENOTSUP;
		result = ENOTSUP;
	}

	key = irq_lock();
	if (generation == wom_command.generation) {
		wom_command.requested = false;
		wom_command.cached = true;
		wom_command.cached_minutes = minutes;
		wom_command.cached_token = token;
		wom_command.result = result;
		wom_command.result_flag = err ? ESB_PING_FLAG_WOM_ERROR
			: ESB_PING_FLAG_WOM_RESULT;
		wom_command.response_pending = true;
	}
	irq_unlock(key);
}

static void esb_wom_prepare_ping(uint8_t *data)
{
	/* Flag/data getters run separately. Re-snapshot a WOM result as one unit
	 * immediately before CRC so an intervening RX cannot splice transactions. */
	unsigned key = irq_lock();
	if (data[7] == ESB_PING_FLAG_WOM_RESULT
	    || data[7] == ESB_PING_FLAG_WOM_ERROR) {
		data[7] = wom_command.response_pending ? wom_command.result_flag : ESB_PONG_FLAG_NORMAL;
		uint16_t result = wom_command.response_pending ? wom_command.result : 0;
		uint16_t token = wom_command.response_pending ? wom_command.cached_token : 0;
		data[8] = result >> 8;
		data[9] = result;
		data[10] = token >> 8;
		data[11] = token;
	}
	irq_unlock(key);
}

typedef void (*esb_remote_cmd_fn)(void);

struct esb_remote_cmd {
	uint8_t flag;
	const char *name;
	esb_remote_cmd_fn fn;
};

static void remote_print_meow(void);

static int esb_remote_cmd_shutdown(void)
{
	LOG_WRN("Executing remote command: SHUTDOWN");
	if (!shutdown_feedback_request || shutdown_feedback_generation != executing_shutdown_generation) {
		shutdown_feedback_generation = executing_shutdown_generation;
		shutdown_feedback_request = led_request_id();
		shutdown_accepted_event = led_event_id();
		shutdown_terminal_event = led_event_id();
	}
	return sys_command_shutdown_request(shutdown_feedback_request, shutdown_accepted_event, shutdown_terminal_event);
}

static void esb_remote_cmd_calibrate(void)
{
	LOG_INF("Executing remote command: CALIBRATE");
	sensor_request_calibration();
}

static void esb_remote_cmd_calibrate_acc(void)
{
#if CONFIG_SENSOR_USE_ACCEL_CALIBRATION
	LOG_INF("Executing remote command: accelerometer calibration (18 orientations)");
	sensor_request_calibration_accel();
#else
	LOG_WRN("Remote accelerometer calibration not supported (disabled in config)");
	cal_event_reject(CAL_KIND_ACCEL_POSES, CAL_REASON_UNSUPPORTED);
	tracker_events_notify();
	led_request_event(LED_OWNER_ACC, led_request_id(), led_event_id(), LED_REJECTED);
#endif
}

static void esb_remote_cmd_meow(void)
{
	LOG_INF("Executing remote command: MEOW");
	remote_print_meow();
}

static void esb_remote_cmd_scan(void)
{
	LOG_INF("Executing remote command: SCAN");
	int err = sensor_request_scan(true, true);
	if (err) {
		LOG_ERR("Remote sensor scan failed: %d", err);
	}
}

#if CONFIG_SENSOR_USE_MAGNETOMETER
static void esb_remote_cmd_mag_clear(void)
{
	LOG_INF("Executing remote command: MAG_CLEAR");
	sensor_calibration_clear_mag(NULL, true, true);
}

static void esb_remote_cmd_mag_cal(void)
{
	LOG_INF("Executing remote command: MAG_CAL");
	sensor_request_calibration_mag();
}

static void esb_remote_cmd_mag_on(void)
{
	LOG_INF("Executing remote command: MAG_ON");
	sensor_set_mag_enabled(true);
}

static void esb_remote_cmd_mag_off(void)
{
	LOG_INF("Executing remote command: MAG_OFF");
	sensor_set_mag_enabled(false);
}

static void esb_remote_cmd_mag_auto_on(void)
{
	LOG_INF("Executing remote command: MAG_AUTO_ON");
	sensor_calibration_set_online_mag_enabled(true);
}

static void esb_remote_cmd_mag_auto_off(void)
{
	LOG_INF("Executing remote command: MAG_AUTO_OFF");
	sensor_calibration_set_online_mag_enabled(false);
}
#endif

static void esb_remote_cmd_tcal_on(void)
{
#if CONFIG_SENSOR_USE_TCAL
	LOG_INF("Executing remote command: TCAL_ON");
	sensor_tcal_set_enabled(true);
#else
	led_request_event(LED_OWNER_TCAL, led_request_id(), led_event_id(), LED_REJECTED);
#endif
}

static void esb_remote_cmd_tcal_off(void)
{
#if CONFIG_SENSOR_USE_TCAL
	LOG_INF("Executing remote command: TCAL_OFF");
	sensor_tcal_set_enabled(false);
#else
	led_request_event(LED_OWNER_TCAL, led_request_id(), led_event_id(), LED_REJECTED);
#endif
}

static void esb_remote_cmd_tcal_heated_start(void)
{
#if CONFIG_SENSOR_TCAL_HEATED
	/* Consume this request even on refusal; never retry a rejected start later.
	 * The radio echo acknowledges delivery, not heater acceptance. */
	int err = sensor_tcal_heated_start(CONFIG_SENSOR_TCAL_HEATED_DEFAULT_TARGET_C);
	if (err) {
		LOG_WRN("Remote command: TCAL_HEATED_START rejected: %d", err);
	} else {
		LOG_INF("Executing remote command: TCAL_HEATED_START");
	}
#else
	LOG_WRN("Remote command: TCAL_HEATED_START unsupported (heated T-Cal disabled)");
	led_request_event(LED_OWNER_TCAL, led_request_id(), led_event_id(), LED_REJECTED);
#endif
}

static void esb_remote_cmd_tdma_on(void)
{
	LOG_INF("Executing remote command: TDMA_ON");
	tdma_user_set_enabled(true);
}

static void esb_remote_cmd_tdma_off(void)
{
	LOG_INF("Executing remote command: TDMA_OFF");
	tdma_user_set_enabled(false);
}

static void esb_remote_cmd_test_mode_on(void)
{
	/* Optional target TPS rides in PING data[8-9]; 0 = built-in default.
	 * Read the pre-execution snapshot (see esb_thread) so a PONG landing
	 * mid-execution cannot split apply/ack across different values. */
	uint16_t tps = executing_test_rate_tps;
	test_mode_set_target_tps(tps);
	test_mode_user_set(true);
	if (tps == 0) {
		LOG_INF("Executing remote command: TEST_MODE_ON (default rate)");
		return;
	}
	/* Field-diagnosis view: raw target vs capacity-clamped effective rate. */
	uint16_t effective_tps = test_mode_effective_tps();
	uint16_t frame_ticks = tdma_frame_ticks_get();
	LOG_INF(
		"Executing remote command: TEST_MODE_ON target=%u TPS effective=%u TPS (frame=%u ticks)",
		tps,
		effective_tps,
		frame_ticks
	);
}

static void esb_remote_cmd_test_mode_off(void)
{
	LOG_INF("Executing remote command: TEST_MODE_OFF");
	test_mode_user_set(false);
}

static void esb_remote_cmd_reboot(void)
{
	LOG_WRN("Executing remote command: REBOOT");
	int err = sys_user_reboot();
	if (err) {
		LOG_WRN("Reboot request rejected: %d", err);
	}
}

static void esb_remote_cmd_clear(void)
{
	LOG_WRN("Executing remote command: CLEAR (clear pairing)");
	esb_clear_pair();
}

static void esb_remote_cmd_dfu(void)
{
#if CONFIG_BUILD_OUTPUT_UF2 || CONFIG_BOARD_HAS_NRF5_BOOTLOADER || CONFIG_BOOTLOADER_MCUBOOT
	LOG_WRN("Executing remote command: DFU (enter bootloader)");
	sys_enter_dfu(false);
#else
	LOG_WRN("Remote command: DFU not supported (no bootloader)");
	led_request_event(LED_OWNER_SYSTEM, led_request_id(), led_event_id(), LED_REJECTED);
#endif
}

static void esb_remote_cmd_dfu_ota(void)
{
#if CONFIG_BUILD_OUTPUT_UF2 || CONFIG_BOARD_HAS_NRF5_BOOTLOADER || CONFIG_BOOTLOADER_MCUBOOT
	LOG_WRN("Executing remote command: DFU_OTA (enter OTA bootloader)");
	sys_enter_dfu(true);
#else
	LOG_WRN("Remote command: DFU_OTA not supported (no bootloader)");
	led_request_event(LED_OWNER_SYSTEM, led_request_id(), led_event_id(), LED_REJECTED);
#endif
}

static void esb_remote_cmd_set_channel(void)
{
	LOG_INF("Executing remote command: SET_CHANNEL to %u", executing_channel_value);
	int err = channel_control_set(executing_channel_value);
	if (err) {
		LOG_ERR("Channel update failed: %d (RAM/radio may already be updated)", err);
	} else {
		LOG_INF("RF channel saved and ESB reinitialized with channel %u", executing_channel_value);
	}
}

static void esb_remote_cmd_clear_channel(void)
{
	LOG_INF("Executing remote command: CLEAR_CHANNEL (restore default)");
	int err = channel_control_reset();
	if (err) {
		LOG_ERR("Channel reset failed: %d (RAM/radio may already be updated)", err);
	} else {
		LOG_INF("RF channel cleared and ESB reinitialized with default channel %u", RADIO_RF_CHANNEL);
	}
}

static void esb_remote_cmd_sens_set(void)
{
	LOG_INF("Executing remote command: SENS_SET");
	int err = sensor_calibration_set_sensitivity(received_sens_data);
	if (err) {
		LOG_ERR("Sensitivity update failed: %d", err);
	}
}

static void esb_remote_cmd_sens_reset(void)
{
	LOG_INF("Executing remote command: SENS_RESET");
	int err = sensor_calibration_reset_sensitivity();
	if (err) {
		LOG_ERR("Sensitivity reset failed: %d", err);
	}
}

static void esb_remote_cmd_sens_auto(void)
{
	LOG_INF(
		"Executing remote command: SENS_AUTO axis=%u revolutions=%u",
		received_sens_auto_axis,
		received_sens_auto_revolutions
	);
#if CONFIG_SENSOR_USE_SENS_CALIBRATION
	int err = sensor_request_calibration_sens(received_sens_auto_axis, received_sens_auto_revolutions);
	if (err) {
		LOG_ERR("Sensitivity calibration request rejected: %d", err);
	}
#else
	LOG_WRN("Sensitivity calibration not enabled");
	led_request_event(LED_OWNER_SENS, led_request_id(), led_event_id(), LED_REJECTED);
#endif
}

static void esb_remote_cmd_reset_zro(void)
{
	LOG_INF("Executing remote command: RESET_ZRO");
	int err = sensor_calibration_reset_imu();
	if (err) {
		LOG_WRN("IMU calibration reset rejected: %d", err);
	}
}

static void esb_remote_cmd_reset_acc(void)
{
	LOG_INF("Executing remote command: RESET_ACC");
	int err = sensor_calibration_reset_accel();
	if (err) {
		LOG_WRN("Accelerometer calibration reset rejected: %d", err);
	}
}

static void esb_remote_cmd_reset_bat(void)
{
	LOG_INF("Executing remote command: RESET_BAT");
	sys_reset_battery_tracker();
}

static void esb_remote_cmd_reset_tcal(void)
{
	LOG_INF("Executing remote command: RESET_TCAL");
#if CONFIG_SENSOR_USE_TCAL
	sensor_tcal_clear();
#else
	LOG_WRN("Temperature calibration not enabled");
	led_request_event(LED_OWNER_TCAL, led_request_id(), led_event_id(), LED_REJECTED);
#endif
}

static void esb_remote_cmd_tcal_auto_on(void)
{
#if CONFIG_SENSOR_USE_TCAL
	LOG_INF("Executing remote command: TCAL_AUTO_ON");
	sensor_tcal_set_auto_calibration(true);
#else
	LOG_WRN("Remote command: TCAL_AUTO_ON not supported (T-Cal disabled in config)");
	led_request_event(LED_OWNER_TCAL, led_request_id(), led_event_id(), LED_REJECTED);
#endif
}

static void esb_remote_cmd_tcal_auto_off(void)
{
#if CONFIG_SENSOR_USE_TCAL
	LOG_INF("Executing remote command: TCAL_AUTO_OFF");
	sensor_tcal_set_auto_calibration(false);
#else
	LOG_WRN("Remote command: TCAL_AUTO_OFF not supported (T-Cal disabled in config)");
	led_request_event(LED_OWNER_TCAL, led_request_id(), led_event_id(), LED_REJECTED);
#endif
}

static void esb_remote_cmd_ping(void)
{
	LOG_INF("Executing remote command: PING");
	led_identify();
}

static void esb_remote_cmd_fusion_reset(void)
{
	LOG_INF("Executing remote command: FUSION_RESET");
	sensor_request_fusion_reset(true);
}

static void esb_remote_cmd_tcal_boot_on(void)
{
#if CONFIG_SENSOR_USE_TCAL
	LOG_INF("Executing remote command: TCAL_BOOT_ON");
	sensor_boot_cal_set_enabled(true);
#else
	LOG_WRN("Remote command: TCAL_BOOT_ON not supported (T-Cal disabled in config)");
	led_request_event(LED_OWNER_TCAL, led_request_id(), led_event_id(), LED_REJECTED);
#endif
}

static void esb_remote_cmd_tcal_boot_off(void)
{
#if CONFIG_SENSOR_USE_TCAL
	LOG_INF("Executing remote command: TCAL_BOOT_OFF");
	sensor_boot_cal_set_enabled(false);
#else
	LOG_WRN("Remote command: TCAL_BOOT_OFF not supported (T-Cal disabled in config)");
	led_request_event(LED_OWNER_TCAL, led_request_id(), led_event_id(), LED_REJECTED);
#endif
}

#if CONFIG_CONNECTION_RAW_COLLECTION
static void esb_remote_cmd_data_collect_on(void)
{
	LOG_INF("Executing remote command: DATA_COLLECT_ON");
	connection_set_data_collection(true);
	test_mode_set(true);  // Prevent sleep during data collection
	led_request_event(LED_OWNER_SENSOR, led_request_id(), led_event_id(), LED_SUCCESS);
}

static void esb_remote_cmd_data_collect_off(void)
{
	LOG_INF("Executing remote command: DATA_COLLECT_OFF");
	connection_set_data_collection(false);
	test_mode_set(false);
	led_request_event(LED_OWNER_SENSOR, led_request_id(), led_event_id(), LED_SUCCESS);
}

static int esb_remote_cmd_data_collect_batch_on(void)
{
	LOG_INF("Executing remote command: DATA_COLLECT_BATCH_ON at %u Hz", executing_batch_rate_hz);
	int err = connection_set_data_collection_batch(true, executing_batch_rate_hz);
	if (err) {
		led_request_event(LED_OWNER_SENSOR, led_request_id(), led_event_id(), LED_REJECTED);
		return err;
	}
	test_mode_set(true);  // Prevent sleep during data collection
	led_request_event(LED_OWNER_SENSOR, led_request_id(), led_event_id(), LED_SUCCESS);
	return 0;
}

static void esb_remote_cmd_data_collect_batch_off(void)
{
	LOG_INF("Executing remote command: DATA_COLLECT_BATCH_OFF");
	connection_set_data_collection_batch(false, 0);
	test_mode_set(false);
	led_request_event(LED_OWNER_SENSOR, led_request_id(), led_event_id(), LED_SUCCESS);
}
#endif

static const struct esb_remote_cmd esb_remote_cmds[] = {
	{ESB_PONG_FLAG_SHUTDOWN, "SHUTDOWN", NULL},
	{ESB_PONG_FLAG_CALIBRATE, "CALIBRATE", esb_remote_cmd_calibrate},
	{ESB_PONG_FLAG_CALIBRATE_ACC, "CALIBRATE_ACC", esb_remote_cmd_calibrate_acc},
	{ESB_PONG_FLAG_MEOW, "MEOW", esb_remote_cmd_meow},
	{ESB_PONG_FLAG_SCAN, "SCAN", esb_remote_cmd_scan},
#if CONFIG_SENSOR_USE_MAGNETOMETER
	{ESB_PONG_FLAG_MAG_CLEAR, "MAG_CLEAR", esb_remote_cmd_mag_clear},
	{ESB_PONG_FLAG_MAG_CAL, "MAG_CAL", esb_remote_cmd_mag_cal},
	{ESB_PONG_FLAG_MAG_ON, "MAG_ON", esb_remote_cmd_mag_on},
	{ESB_PONG_FLAG_MAG_OFF, "MAG_OFF", esb_remote_cmd_mag_off},
	{ESB_PONG_FLAG_MAG_AUTO_ON, "MAG_AUTO_ON", esb_remote_cmd_mag_auto_on},
	{ESB_PONG_FLAG_MAG_AUTO_OFF, "MAG_AUTO_OFF", esb_remote_cmd_mag_auto_off},
#endif
	{ESB_PONG_FLAG_REBOOT, "REBOOT", esb_remote_cmd_reboot},
	{ESB_PONG_FLAG_CLEAR, "CLEAR", esb_remote_cmd_clear},
	{ESB_PONG_FLAG_DFU, "DFU", esb_remote_cmd_dfu},
	{ESB_PONG_FLAG_DFU_OTA, "DFU_OTA", esb_remote_cmd_dfu_ota},
	{ESB_PONG_FLAG_SET_CHANNEL, "SET_CHANNEL", esb_remote_cmd_set_channel},
	{ESB_PONG_FLAG_CLEAR_CHANNEL, "CLEAR_CHANNEL", esb_remote_cmd_clear_channel},
	{ESB_PONG_FLAG_SENS_SET, "SENS_SET", esb_remote_cmd_sens_set},
	{ESB_PONG_FLAG_SENS_RESET, "SENS_RESET", esb_remote_cmd_sens_reset},
	{ESB_PONG_FLAG_SENS_AUTO, "SENS_AUTO", esb_remote_cmd_sens_auto},
	{ESB_PONG_FLAG_RESET_ZRO, "RESET_ZRO", esb_remote_cmd_reset_zro},
	{ESB_PONG_FLAG_RESET_ACC, "RESET_ACC", esb_remote_cmd_reset_acc},
	{ESB_PONG_FLAG_RESET_BAT, "RESET_BAT", esb_remote_cmd_reset_bat},
	{ESB_PONG_FLAG_RESET_TCAL, "RESET_TCAL", esb_remote_cmd_reset_tcal},
	{ESB_PONG_FLAG_TCAL_AUTO_ON, "TCAL_AUTO_ON", esb_remote_cmd_tcal_auto_on},
	{ESB_PONG_FLAG_TCAL_AUTO_OFF, "TCAL_AUTO_OFF", esb_remote_cmd_tcal_auto_off},
	{ESB_PONG_FLAG_TCAL_HEATED_START, "TCAL_HEATED_START", esb_remote_cmd_tcal_heated_start},
	{ESB_PONG_FLAG_PING, "PING", esb_remote_cmd_ping},
	{ESB_PONG_FLAG_FUSION_RESET, "FUSION_RESET", esb_remote_cmd_fusion_reset},
	{ESB_PONG_FLAG_TCAL_BOOT_ON, "TCAL_BOOT_ON", esb_remote_cmd_tcal_boot_on},
	{ESB_PONG_FLAG_TCAL_BOOT_OFF, "TCAL_BOOT_OFF", esb_remote_cmd_tcal_boot_off},
	{ESB_PONG_FLAG_TCAL_ON, "TCAL_ON", esb_remote_cmd_tcal_on},
	{ESB_PONG_FLAG_TCAL_OFF, "TCAL_OFF", esb_remote_cmd_tcal_off},
	{ESB_PONG_FLAG_TDMA_ON, "TDMA_ON", esb_remote_cmd_tdma_on},
	{ESB_PONG_FLAG_TDMA_OFF, "TDMA_OFF", esb_remote_cmd_tdma_off},
	{ESB_PONG_FLAG_TEST_MODE_ON, "TEST_MODE_ON", esb_remote_cmd_test_mode_on},
	{ESB_PONG_FLAG_TEST_MODE_OFF, "TEST_MODE_OFF", esb_remote_cmd_test_mode_off},
#if CONFIG_CONNECTION_RAW_COLLECTION
	{ESB_PONG_FLAG_DATA_COLLECT_ON, "DATA_COLLECT_ON", esb_remote_cmd_data_collect_on},
	{ESB_PONG_FLAG_DATA_COLLECT_OFF, "DATA_COLLECT_OFF", esb_remote_cmd_data_collect_off},
	{ESB_PONG_FLAG_DATA_COLLECT_BATCH_ON, "DATA_COLLECT_BATCH_ON", NULL},
	{ESB_PONG_FLAG_DATA_COLLECT_BATCH_OFF, "DATA_COLLECT_BATCH_OFF", esb_remote_cmd_data_collect_batch_off},
	{ESB_PONG_FLAG_DATA_COLLECT_METADATA, "DATA_COLLECT_METADATA", NULL},
#endif
};

static bool esb_pong_flag_known(uint8_t flag)
{
#ifdef ZC_BOARD_BL702S
	if (flag == ZC_POWER_PONG) return true;
#endif
	/* Exclude retired OTA commands and unassigned flags. */
	return flag == ZC_SERIAL_PONG || flag <= ESB_PONG_FLAG_WOM_CONTROL
		|| (flag > ESB_PONG_FLAG_OTA_UNSUPPRESS
		    && flag <= ESB_PONG_FLAG_DATA_COLLECT_METADATA);
}

static const char *esb_remote_cmd_name(uint8_t flag)
{
	for (size_t i = 0; i < ARRAY_SIZE(esb_remote_cmds); i++) {
		if (esb_remote_cmds[i].flag == flag) {
			return esb_remote_cmds[i].name;
		}
	}
	return "UNKNOWN";
}

/* Only a matched PING can carry app control (QUERY, BEGIN, ABORT). A new
 * BEGIN and a following ABORT fit without buffering any image data. */
struct pending_control { uint8_t n, b[ZC_BEGIN_LEN]; };
static struct pending_control controls[2];
static uint8_t control_rd, control_count;
// Server time synchronization for TDMA scheduling (using ticks)
static bool server_time_synced = false;

static int64_t net_tick_difference(uint32_t a, uint32_t b)
{
	uint32_t difference = a - b;
	return difference < 0x80000000U ? (int64_t)difference
		: (int64_t)difference - 0x100000000LL;
}

/* Reassemble a wrapping 32-bit kernel-tick stamp onto the 64-bit monotonic
 * timeline: the nearest 64-bit value whose low 32 bits equal short_ticks.
 * Valid for stamps within +/-2^31 kernel ticks of the current time. */
static inline uint64_t kernel_ticks_extend32(uint32_t short_ticks)
{
	uint64_t now = k_uptime_ticks();
	uint64_t candidate = (now & ~(uint64_t)0xFFFFFFFFULL) | short_ticks;
	int64_t diff = (int64_t)(candidate - now);
	if (diff < -(int64_t)0x80000000LL) {
		candidate += 0x100000000ULL;
	} else if (diff > (int64_t)0x7FFFFFFFLL) {
		candidate -= 0x100000000ULL;
	}
	return candidate;
}

struct esb_sync_filter {
	uint32_t offset;
	uint32_t last_local_ticks;
	uint32_t reference_offset;
	uint32_t reference_local_ticks;
	int32_t skew_ppb;
	uint32_t update_count;
	bool initialized;
};
static struct esb_sync_filter sync_filter;

static uint32_t g_last_rx_raw_ticks = 0;
static int64_t g_last_sync_timestamp = 0;
#define TIME_SYNC_TIMEOUT_MS 15000

// Clock skew compensation (tracker vs receiver crystal frequency difference)
#define SKEW_REF_REFRESH_TICKS (60 * 32768)  // Refresh skew reference every ~60s

// Minimum RTT tracking for PONG acceptance threshold and diagnostics.
// Init to ~305µs (10 ticks): conservative estimate for clean 2Mbps ESB RTT.
static uint32_t g_min_rtt_ticks = 10;
static uint32_t g_min_rtt_age = 0; // PONGs since last min_rtt update
#define MIN_RTT_AGE_LIMIT 120      // Age out after ~120 PONGs (~2 min at 1/s)
#define MIN_RTT_CEILING   20       // Never age beyond this (conservative upper bound)

#define RECEIVER_RESTART_BACKWARD_TICKS (32768U * 2U)
static uint32_t receiver_restart_detections;
// Warm-up counter: first few PONGs use faster EMA for quick convergence
#define SYNC_WARM_UP_COUNT 5

// Meow arrays for remote meow command
static const char *meows[] = {
	"Mew", "Meww", "Meow", "Meow meow", "Mrrrp", "Mrrf", "Mreow", "Mrrrow", "Mrrr", "Purr",
	"mew", "meww", "meow", "meow meow", "mrrrp", "mrrf", "mreow", "mrrrow", "mrrr", "purr",
};
static const char *meow_punctuations[] = {".", "?", "!", "-", "~", ""};
static const char *meow_suffixes[]
	= {" :3", " :3c", " ;3", " ;3c", " x3", " x3c", " X3", " X3c", " >:3", " >:3c", " >;3", " >;3c", ""};

static void remote_print_meow(void)
{
	int64_t ticks = k_uptime_ticks();
	ticks %= ARRAY_SIZE(meows) * ARRAY_SIZE(meow_punctuations) * ARRAY_SIZE(meow_suffixes);
	uint8_t meow = ticks / (ARRAY_SIZE(meow_punctuations) * ARRAY_SIZE(meow_suffixes));
	ticks %= (ARRAY_SIZE(meow_punctuations) * ARRAY_SIZE(meow_suffixes));
	uint8_t punctuation = ticks / ARRAY_SIZE(meow_suffixes);
	uint8_t suffix = ticks % ARRAY_SIZE(meow_suffixes);
	LOG_INF("%s%s%s", meows[meow], meow_punctuations[punctuation], meow_suffixes[suffix]);
}

static bool esb_remote_command_supported(uint8_t cmd)
{
	switch (cmd) {
#if !CONFIG_CONNECTION_RAW_COLLECTION
	case ESB_PONG_FLAG_DATA_COLLECT_ON:
	case ESB_PONG_FLAG_DATA_COLLECT_OFF:
	case ESB_PONG_FLAG_DATA_COLLECT_BATCH_ON:
	case ESB_PONG_FLAG_DATA_COLLECT_BATCH_OFF:
	case ESB_PONG_FLAG_DATA_COLLECT_METADATA:
#endif
#if !CONFIG_SENSOR_USE_MAGNETOMETER
	case ESB_PONG_FLAG_MAG_ON:
	case ESB_PONG_FLAG_MAG_OFF:
	case ESB_PONG_FLAG_MAG_CLEAR:
	case ESB_PONG_FLAG_MAG_CAL:
	case ESB_PONG_FLAG_MAG_AUTO_ON:
	case ESB_PONG_FLAG_MAG_AUTO_OFF:
#endif
#if !CONFIG_CONNECTION_RAW_COLLECTION || !CONFIG_SENSOR_USE_MAGNETOMETER
		return false;
#endif
	default:
		return true;
	}
}

static int esb_remote_command_execute(uint8_t cmd)
{
	if (!esb_remote_command_supported(cmd)) {
		LOG_WRN("Remote command 0x%02X unavailable in this firmware", cmd);
		enum led_owner owner = LED_OWNER_SENSOR;
		if (cmd == ESB_PONG_FLAG_MAG_ON || cmd == ESB_PONG_FLAG_MAG_OFF
		    || cmd == ESB_PONG_FLAG_MAG_CLEAR || cmd == ESB_PONG_FLAG_MAG_CAL
		    || cmd == ESB_PONG_FLAG_MAG_AUTO_ON || cmd == ESB_PONG_FLAG_MAG_AUTO_OFF) {
			owner = LED_OWNER_MAG;
			if (cmd == ESB_PONG_FLAG_MAG_CAL) {
				cal_event_reject(CAL_KIND_MAG_MANUAL, CAL_REASON_UNSUPPORTED);
				tracker_events_notify();
			} else if (cmd == ESB_PONG_FLAG_MAG_AUTO_ON || cmd == ESB_PONG_FLAG_MAG_AUTO_OFF) {
				cal_event_reject(CAL_KIND_MAG_ONLINE, CAL_REASON_UNSUPPORTED);
				tracker_events_notify();
			}
		}
		led_request_event(owner, led_request_id(), led_event_id(), LED_REJECTED);
		return -ENOTSUP;
	}
	/* These requests may be refused. Do not acknowledge them until accepted. */
	if (cmd == ESB_PONG_FLAG_SHUTDOWN) {
		return esb_remote_cmd_shutdown();
	}
#if CONFIG_CONNECTION_RAW_COLLECTION
	if (cmd == ESB_PONG_FLAG_DATA_COLLECT_BATCH_ON) {
		return esb_remote_cmd_data_collect_batch_on();
	}
#endif
	for (size_t i = 0; i < ARRAY_SIZE(esb_remote_cmds); i++) {
		if (esb_remote_cmds[i].flag == cmd) {
			if (esb_remote_cmds[i].fn) {
				esb_remote_cmds[i].fn();
			}
			return 0;
		}
	}
	LOG_WRN("Unknown remote command: 0x%02X", cmd);
	return -EINVAL;
}



static uint8_t tracker_id = 0;
static void set_tracker_id(uint8_t id)
{
	tracker_id = id;
}

static atomic_t tx_failed_pop_pending;
static void drop_failed_tx_payload(void)
{
	int err = esb_pop_tx();

	if (err == 0) {
		LOG_DBG("Dropped failed TX payload from ESB FIFO");
	} else if (err == -EBUSY) {
		atomic_set(&tx_failed_pop_pending, 1);
		LOG_DBG("Deferring failed TX payload drop: ESB busy");
	} else if (err != -ENODATA) {
		LOG_WRN("Failed to drop failed TX payload: %d", err);
	}
}

static void drop_failed_tx_payload_if_pending(void)
{
	if (atomic_cas(&tx_failed_pop_pending, 1, 0)) {
		drop_failed_tx_payload();
	}
}

struct esb_sync_sample {
	uint32_t local_ticks;
	uint32_t offset;
};

static int64_t esb_sync_filter_update(
	struct esb_sync_filter *state, const struct esb_sync_sample *sample
)
{
	int64_t innovation = 0;
	uint32_t prev_sync_local_ticks = state->last_local_ticks;
	state->last_local_ticks = sample->local_ticks;

	if (!state->initialized) {
		state->offset = sample->offset;
		state->reference_offset = sample->offset;
		state->reference_local_ticks = sample->local_ticks;
		state->update_count = 0;
		state->initialized = true;
	} else {
		uint32_t delta_from_ref = sample->local_ticks - state->reference_local_ticks;
		int64_t predicted_drift = (int64_t)state->skew_ppb
			* delta_from_ref / 1000000000LL;
		uint32_t predicted_offset = state->reference_offset + (uint32_t)predicted_drift;
		innovation = net_tick_difference(sample->offset, predicted_offset);
		if (innovation > 32000 || innovation < -32000) {
			state->offset = sample->offset;
			state->reference_offset = sample->offset;
			state->reference_local_ticks = sample->local_ticks;
			state->skew_ppb = 0;
		} else {
			if (delta_from_ref >= 32768) {
				int64_t total_drift = net_tick_difference(sample->offset, state->reference_offset);
				int64_t raw_skew_ppb = total_drift * 1000000000LL / delta_from_ref;
				int64_t filtered_skew = (int64_t)state->skew_ppb
					+ (raw_skew_ppb - state->skew_ppb) / 4;
				state->skew_ppb = (int32_t)CLAMP(filtered_skew, INT32_MIN, INT32_MAX);
			}
			state->update_count++;
			uint32_t delta_since_sync = sample->local_ticks - prev_sync_local_ticks;
			uint32_t predicted_current = state->offset
				+ (uint32_t)((int64_t)state->skew_ppb * delta_since_sync / 1000000000LL);
			int64_t offset_innovation = net_tick_difference(sample->offset, predicted_current);
			if (state->update_count <= SYNC_WARM_UP_COUNT) {
				state->offset = predicted_current + (uint32_t)((offset_innovation * 3 + 2) / 4);
			} else {
				state->offset = predicted_current + (uint32_t)((offset_innovation + 2) / 4);
			}
			if (delta_from_ref > SKEW_REF_REFRESH_TICKS) {
				state->reference_offset = sample->offset;
				state->reference_local_ticks = sample->local_ticks;
			}
		}
	}
	return innovation;
}

static void esb_clear_time_sync_state(void)
{
#ifdef ZC_BOARD_BL702S
	zc_power_allow(false);
#endif
	zc_slot_cancel();
	control_count = control_rd = 0;
	zc_serial_disconnect();
	server_time_synced = false;
	sync_filter.initialized = false;
	g_last_sync_timestamp = 0;
	g_last_rx_raw_ticks = 0;
	sync_filter.last_local_ticks = 0;
	sync_filter.offset = 0;
	sync_filter.skew_ppb = 0;
	sync_filter.reference_offset = 0;
	sync_filter.reference_local_ticks = 0;
	g_min_rtt_ticks = 10;
	sync_filter.update_count = 0;
}


uint32_t esb_get_ping_backoff_ms(void)
{
	return ping_failures >= PING_BACKOFF_LVL1_THRESHOLD ? PING_BACKOFF_LVL1_MS : 0;
}

static void esb_ping_timeout(int64_t now)
{
	bool threshold_reached = false;
	unsigned key = irq_lock();
	if (ping_pending && now >= ping_send_time
	    && now - ping_send_time > (get_ping_interval_ms() - 100)) {
		ping_pending = false;
		ping_failed = true;
#ifdef ZC_BOARD_BL702S
		zc_power_allow(false);
#endif
		ping_success_streak = 0;
		ping_failures++;
		if (ping_failures == TX_ERROR_THRESHOLD) {
			connection_error_start_time = now;
			esb_conn_state = ESB_ST_RECOVERING;
			threshold_reached = true;
		}
	}
	irq_unlock(key);
	if (threshold_reached) {
		LOG_WRN("Ping failure threshold reached (%d failures), starting timeout timer",
			TX_ERROR_THRESHOLD);
	}
}

static void esb_receive_pong(const struct esb_payload *payload)
{
	if (payload->data[0] == ESB_PONG_TYPE) {
		// check CRC first
		uint8_t crc_calc = crc8_ccitt(0x07, payload->data, ESB_PONG_LEN - 1);
		if (payload->data[ESB_PONG_LEN - 1] != crc_calc) {
			LOG_WRN("PONG CRC mismatch");
			return;
		}
		uint8_t rx_id = payload->data[1];
		if (rx_id != tracker_id) {
			return;
		}
		uint8_t pong_flags = payload->data[7];
		if (!ping_pending || payload->data[2] != ping_ctr_sent) {
			return;
		}
#ifdef ZC_BOARD_BL702S
		zc_power_allow(false);
#endif
		if (pong_flags == ESB_PONG_FLAG_CHANNEL_CONFIRM) {
			uint8_t advertised = payload->data[8];
			if (!ping_channel_confirm_sent || advertised > 100
			    || payload->data[9] != ESB_CHANNEL_CONFIRM_VERSION
			    || payload->data[10] != 0 || payload->data[11] != 0) {
				return;
			}
			if (advertised != radio_channel) {
				/* IRQ publishes intent; only the idle TX owner retunes. */
				channel_confirmed = false;
				channel_redirect = advertised;
				atomic_set(&channel_redirect_pending, true);
				channel_wait_normal = true;
				atomic_set(&channel_found, false);
				ping_pending = false;
				return;
			}
			channel_confirmed = true;
		} else {
			if (!esb_pong_flag_known(pong_flags)) {
				return;
			}
			if (!channel_confirmed) {
				return;
			}
		}
		if (atomic_get(&channel_redirect_pending)) {
			return;
		}
		int64_t received_ms = k_ticks_to_ms_floor64(kernel_ticks_extend32(payload->rx_ticks));
		own_pong_time = received_ms;
		own_pong_seen = true;
		atomic_set(&channel_heard, true);
		uint8_t rx_ctr = payload->data[2];
		// set ping valid first
		ping_pending = false;
		ping_failed = false;
		ping_failures = 0;
		esb_conn_state = ESB_ST_PAIRED;
		if (get_status(SYS_STATUS_CONNECTION_ERROR)) {
			ping_success_streak++;
			if (ping_success_streak >= PING_RECOVERY_THRESHOLD) {
				set_status(SYS_STATUS_CONNECTION_ERROR, false);
				connection_error_start_time = 0;
				shutdown_requested = false;
				ping_success_streak = 0;
			}
		} else {
			ping_success_streak = 0;
		}

		uint32_t ping_rx_ticks = sys_get_be32(&payload->data[3]);

		uint32_t rtt_us = 0;
		float pong_sens_data[3] = {0.0f, 0.0f, 0.0f};
		uint8_t pong_sens_auto_axis = 0;
		uint16_t pong_sens_auto_revolutions = 0;
		bool receiver_clock_restarted = false;
		if (pong_flags == ESB_PONG_FLAG_SENS_SET) {
			// Special case: SENS_SET command repurposes time sync bytes for data
			// Skip time sync update
			int16_t x_int = (int16_t)((payload->data[3] << 8) | payload->data[4]);
			int16_t y_int = (int16_t)((payload->data[5] << 8) | payload->data[6]);
			int16_t z_int = (int16_t)((payload->data[8] << 8) | payload->data[9]);

			pong_sens_data[0] = (float)x_int / 100.0f;
			pong_sens_data[1] = (float)y_int / 100.0f;
			pong_sens_data[2] = (float)z_int / 100.0f;

			LOG_INF(
				"Received SENS_SET data: %.2f, %.2f, %.2f",
				(double)pong_sens_data[0],
				(double)pong_sens_data[1],
				(double)pong_sens_data[2]
			);
		} else if (pong_flags == ESB_PONG_FLAG_SENS_AUTO) {
			pong_sens_auto_axis = payload->data[3];
			pong_sens_auto_revolutions
				= ((uint16_t)payload->data[4] << 8) | (uint16_t)payload->data[5];
			if (pong_sens_auto_revolutions == 0) {
				LOG_INF("Received SENS_AUTO data: axis=%u, revolutions=default", pong_sens_auto_axis);
			} else {
				LOG_INF(
					"Received SENS_AUTO data: axis=%u, revolutions=%u",
					pong_sens_auto_axis,
					pong_sens_auto_revolutions
				);
			}
		} else {
			uint32_t rx_difference = ping_rx_ticks - g_last_rx_raw_ticks;
			receiver_clock_restarted = sync_filter.initialized
				&& rx_difference > 0x80000000U
				&& 0U - rx_difference > RECEIVER_RESTART_BACKWARD_TICKS;
			if (receiver_clock_restarted) {
				receiver_restart_detections++;
				LOG_WRN(
					"Receiver clock restart detected old=%u new=%u count=%u",
					g_last_rx_raw_ticks,
					ping_rx_ticks,
					receiver_restart_detections
				);
				/* A restarted receiver may reuse the previous 8-bit
				 * layout epoch. Stop ordinary data until fresh channel
				 * proof, time sync and a usable NORMAL re-enable TDMA. */
				channel_wait_normal = true;
				atomic_set(&channel_found, false);
				channel_confirmed = false;
				esb_clear_time_sync_state();
				esb_wom_reset();
				tdma_set_enabled(false);
				ping_failures = 0;
				connection_request_ping_resync();
				/* Do not accept this pre-proof PONG as the new
				 * schedule or execute its control payload. */
				return;
			}
			// ====================================================================
			// RTT and Server Time Offset Calculation (Reference-Point Model)
			// ====================================================================
			// In ESB, the return path (ACK) has FIXED delay regardless of
			// retransmissions. All retransmission time is on the forward path.
			//
			// No retransmit:    T1 --[air]--> T2,  T4 <--[ACK]-- T3≈T2
			// With retransmit:  T1 --[fail]--[fail]--[air]--> T2
			//                   T4 <--[ACK]-- T3≈T2
			//
			// offset = T2 - T4 (constant one-way bias cancels for TDMA)
			// ====================================================================
			/* T4 = ACK RX stamp exported by the ESB lib (radio
			 * moment), retained with this reply. RTT keeps
			 * the kernel-domain pair, and only the network-domain
			 * view extends it to the nearest 64-bit epoch. */
			uint32_t t4_ticks = payload->tx_ref_ticks;
			uint32_t t4_net_ticks =
				(uint32_t)net_ticks_from_kernel64(kernel_ticks_extend32(t4_ticks));

			// Calculate full RTT: from PING send (T1) to PONG receive (T4)
			uint32_t rtt_ticks = payload->tx_rtt_ticks;
			rtt_us = k_ticks_to_us_floor32(rtt_ticks);

			// Track minimum RTT (no-retransmission baseline)
			// with aging: if min hasn't been refreshed in
			// MIN_RTT_AGE_LIMIT PONGs, nudge it upward by 1 tick
			// to recover from anomalously low measurements.
			if (rtt_ticks > 0 && rtt_ticks <= g_min_rtt_ticks) {
				g_min_rtt_ticks = rtt_ticks;
				g_min_rtt_age = 0;
			} else {
				g_min_rtt_age++;
				if (g_min_rtt_age >= MIN_RTT_AGE_LIMIT &&
				    g_min_rtt_ticks < MIN_RTT_CEILING) {
					g_min_rtt_ticks++;
					g_min_rtt_age = 0;
					LOG_DBG("min_rtt aged up to %u ticks", g_min_rtt_ticks);
				}
			}

			// log ping and rtt
			if (rtt_us > 1000) {
				LOG_DBG(
					"PONG ok, ack rtt=%u.%03u ms (ctr=%u)",
					(unsigned)(rtt_us / 1000),
					(unsigned)(rtt_us % 1000),
					rx_ctr
				);
			} else if (rtt_us < 1000) {
				LOG_DBG("PONG ok, ack rtt=%u us (ctr=%u)", (unsigned)rtt_us, rx_ctr);
			}

			/*
			 * Adaptive RTT acceptance threshold.
			 * Accept PONGs with RTT up to 4× min_rtt (handles minor
			 * retransmissions) or 1000µs absolute floor (during min_rtt
			 * warm-up when min is unreliable).
			 */
			uint32_t rtt_threshold_us = k_ticks_to_us_floor32(g_min_rtt_ticks * 4);
			if (rtt_threshold_us < 1000) {
				rtt_threshold_us = 1000;
			}
			if (rtt_us < rtt_threshold_us) {
				// Reference-point offset: T2 - T4
				// The constant one-way delay bias is the same for
				// all trackers and cancels out in TDMA slot alignment.
				// Decoupling from min_rtt avoids noise injection when
				// min_rtt ages/updates.
				uint32_t server_offset_ticks = ping_rx_ticks - t4_net_ticks;

				g_last_rx_raw_ticks = ping_rx_ticks;
				g_last_sync_timestamp = received_ms;
				struct esb_sync_sample sample = {
					.local_ticks = t4_net_ticks,
					.offset = server_offset_ticks,
				};
				bool initialized = sync_filter.initialized;
				uint32_t old_offset = sync_filter.offset;
				int64_t innovation = esb_sync_filter_update(&sync_filter, &sample);
				if (!initialized) {
					LOG_DBG("Server offset initialized: %u ticks", sample.offset);
				} else if (innovation > 32000 || innovation < -32000) {
					LOG_WRN(
						"Large offset jump detected (%lld ticks), resetting (old=%u new=%u)",
						(long long)innovation, old_offset, sample.offset
					);
				} else {
					LOG_DBG(
						"Offset update: innovation=%lld offset=%u skew=%d ppb (rtt=%u min=%u)",
						(long long)innovation, sync_filter.offset, sync_filter.skew_ppb,
						rtt_ticks, g_min_rtt_ticks
					);
				}

				server_time_synced = true;
				zc_slot_cancel();

			}
		}

		/* Dedicated replies never touch TDMA or command/echo state. */
#ifdef ZC_BOARD_BL702S
		if (pong_flags == ZC_POWER_PONG) {
			if (server_time_synced && !channel_wait_normal && !channel_search &&
			    !esb_ota_is_active() && zc_power_granted(payload->data+8, tdma_get_config_epoch()))
				zc_power_allow(true);
			return;
		}
#endif
		if (pong_flags == ESB_PONG_FLAG_CHANNEL_CONFIRM) {
			return;
		}
		if (pong_flags == ZC_SERIAL_PONG) {
			if (!channel_wait_normal && !channel_search && !esb_ota_is_active())
				zc_serial_pong(payload->data+8);
			return;
		}
		/* NORMAL retains the legacy slot/total layout. */
		if (pong_flags == ESB_PONG_FLAG_NORMAL) {
			uint8_t tdma_slot   = payload->data[8];
			uint8_t tdma_total  = payload->data[9];
			uint8_t tdma_sticks = payload->data[10];
			uint8_t tdma_epoch  = payload->data[11];

			if (channel_wait_normal || tdma_epoch != tdma_get_config_epoch()) {
				bool valid_schedule = tdma_update_config(
					tdma_slot, tdma_total, tdma_sticks, tdma_epoch
				);
				if (valid_schedule && server_time_synced && channel_wait_normal) {
					atomic_set(&channel_found, true);
				}
			}
		}

		if (pong_flags == ESB_PONG_FLAG_WOM_CONTROL) {
#if CONFIG_CONNECTION_RAW_COLLECTION
			metadata_echo_pending = false;
#endif
			esb_wom_receive(sys_get_be16(&payload->data[8]),
				sys_get_be16(&payload->data[10]));
#if CONFIG_CONNECTION_RAW_COLLECTION
		} else if (pong_flags == ESB_PONG_FLAG_DATA_COLLECT_METADATA) {
			received_metadata_mask = payload->data[8];
			received_metadata_chunk = payload->data[9];
			received_metadata_token = sys_get_be16(&payload->data[10]);
			connection_request_raw_metadata(
				received_metadata_mask, received_metadata_chunk, received_metadata_token);
			metadata_echo_pending = true;
#endif
		} else if (pong_flags != ESB_PONG_FLAG_NORMAL) {
			/* Real controls may supersede a pending metadata echo. */
#if CONFIG_CONNECTION_RAW_COLLECTION
			metadata_echo_pending = false;
#endif
			esb_wom_reset();
			uint16_t pong_test_rate_tps = pong_flags == ESB_PONG_FLAG_TEST_MODE_ON
				&& payload->length >= 10 ? sys_get_be16(&payload->data[8]) : 0;
#if CONFIG_CONNECTION_RAW_COLLECTION
			uint8_t pong_batch_rate_hz = pong_flags == ESB_PONG_FLAG_DATA_COLLECT_BATCH_ON
				&& payload->length >= 9 ? payload->data[8] : 0;
#endif
			bool test_rate_changed = pong_flags == ESB_PONG_FLAG_TEST_MODE_ON
				&& pong_test_rate_tps != received_test_rate_tps;
#if CONFIG_CONNECTION_RAW_COLLECTION
			bool batch_rate_changed = pong_flags == ESB_PONG_FLAG_DATA_COLLECT_BATCH_ON
				&& pong_batch_rate_hz != received_batch_rate_hz;
#endif
			bool channel_changed = pong_flags == ESB_PONG_FLAG_SET_CHANNEL
				&& sys_get_be32(&payload->data[8]) != received_channel_value;
			if (received_remote_command == ESB_PONG_FLAG_NORMAL
			    || test_rate_changed || channel_changed
#if CONFIG_CONNECTION_RAW_COLLECTION
			    || batch_rate_changed
#endif
			    || ((received_remote_command == acked_remote_command || remote_command_rejected)
			        && pong_flags != received_remote_command)) {
				if (channel_changed && acked_remote_command == ESB_PONG_FLAG_SET_CHANNEL) {
					acked_remote_command = ESB_PONG_FLAG_NORMAL;
				}
				received_remote_command = pong_flags;
				remote_command_rejected = false;
				remote_command_generation++;
				remote_command_receive_time = k_uptime_get();
				if (pong_flags == ESB_PONG_FLAG_SET_CHANNEL) {
					received_channel_value = ((uint32_t)payload->data[8] << 24)
						| ((uint32_t)payload->data[9] << 16)
						| ((uint32_t)payload->data[10] << 8) | payload->data[11];
				} else if (pong_flags == ESB_PONG_FLAG_SENS_SET) {
					memcpy(received_sens_data, pong_sens_data, sizeof(received_sens_data));
				} else if (pong_flags == ESB_PONG_FLAG_SENS_AUTO) {
					received_sens_auto_axis = pong_sens_auto_axis;
					received_sens_auto_revolutions = pong_sens_auto_revolutions;
				} else if (pong_flags == ESB_PONG_FLAG_TEST_MODE_ON) {
					received_test_rate_tps = pong_test_rate_tps;
#if CONFIG_CONNECTION_RAW_COLLECTION
				} else if (pong_flags == ESB_PONG_FLAG_DATA_COLLECT_BATCH_ON) {
					received_batch_rate_hz = pong_batch_rate_hz;
#endif
				}
				LOG_INF("Remote command %s (0x%02X) received",
					esb_remote_cmd_name(pong_flags), pong_flags);
			}
		} else if (!channel_wait_normal && !channel_search) {
			/* A requested proof NORMAL did not consume the low-bit
			 * command/metadata echo. Keep it for the post-proof PING. */
#if CONFIG_CONNECTION_RAW_COLLECTION
			metadata_echo_pending = false;
#endif
			if (wom_command.response_pending
			    && wom_command.sent_token == wom_command.cached_token
			    && wom_command.sent_flag == wom_command.result_flag) {
				wom_command.response_pending = false;
				wom_command.cached = false;
			}
			if (acked_remote_command != ESB_PONG_FLAG_NORMAL
			    || !esb_remote_command_supported(received_remote_command)) {
				received_remote_command = ESB_PONG_FLAG_NORMAL;
				acked_remote_command = ESB_PONG_FLAG_NORMAL;
				remote_command_receive_time = 0;
				remote_command_rejected = false;
				remote_command_generation++;
			}
		}
	}
}

static void event_handler(struct esb_evt const *event)
{
	switch (event->evt_id) {
	case ESB_EVENT_TX_SUCCESS:
		break;
	case ESB_EVENT_TX_FAILED:
		drop_failed_tx_payload();
		if (ping_pending) {
			ping_pending = false;
			ping_failed = true;
#ifdef ZC_BOARD_BL702S
			zc_power_allow(false);
#endif
			ping_failures++;
		}
		break;
	case ESB_EVENT_RX_RECEIVED: {
		int err = 0;
		err = esb_read_rx_payload(&rx_payload);
		if (err == -ENODATA) {
			return;
		}
		if (err) {
			LOG_ERR("Error while reading rx packet: %d", err);
			return;
		}
		if (!paired_addr[0]) // zero, not paired
		{
			if (rx_payload.length == 8) {
				if (!pair_ack_pending) {
					LOG_DBG("Ignoring unsolicited pairing response");
					break;
				}
				if (rx_payload.data[0] != tx_payload_pair.data[0]) {
					LOG_DBG(
						"Ignoring pairing response with mismatched checksum "
						"%02X",
						rx_payload.data[0]
					);
					pair_ack_pending = false;
					break;
				}
				uint64_t responder_addr = 0;
				memcpy(&responder_addr, &rx_payload.data[2], 6);
				responder_addr &= 0xFFFFFFFFFFFFULL;
				uint64_t local_addr = zc_device_address();
				if (responder_addr == local_addr) {
					LOG_WRN(
						"Ignoring pairing response sourced from local device "
						"address"
					);
					pair_ack_pending = false;
					break;
				}
				memcpy(paired_addr, rx_payload.data, sizeof(paired_addr));
				pair_ack_pending = false;
			}
		} else {
			switch (rx_payload.length) {
			case ESB_PONG_LEN: {
				esb_receive_pong(&rx_payload);
			} break;
			case ESB_SENSOR_DATA_LEN: {
				// received other tracker's sensor data, likely due to shared pipe, just ignore
			} break;
			default:
#if CONFIG_CONNECTION_RAW_COLLECTION
				/* ACK payload from receiver carrying ARQ retransmit requests */
				if (rx_payload.length >= 4 &&
				    rx_payload.data[0] == RAW_ARQ_MARKER) {
					uint8_t retx_n = rx_payload.data[1];
					uint8_t max_entries = (rx_payload.length - 2) / 2;
					if (retx_n > max_entries) {
						retx_n = max_entries;
					}
					for (uint8_t i = 0; i < retx_n; i++) {
						uint16_t seq = sys_get_be16(&rx_payload.data[2 + i * 2]);
						(void)connection_request_raw_retransmit(seq);
					}
				}
				/* OTA packets from receiver (in ACK payload) —
				 * queue for deferred processing in thread context
				 * (flash ops and logging not safe in ISR) */
				else
#endif
				if (channel_confirmed && own_pong_seen && !channel_wait_normal && ping_pending &&
				    ((rx_payload.length == ZC_BEGIN_LEN && rx_payload.data[0] == ZC_BEGIN) ||
				     (rx_payload.length == 8 && rx_payload.data[0] == ZC_ABORT) ||
				     (rx_payload.length == 3 && rx_payload.data[0] == ZC_QUERY)) &&
				    rx_payload.data[1] == tracker_id && rx_payload.data[2] == ZC_WIRE_VERSION) {
					ping_pending = false;
					unsigned key = irq_lock();
					if (control_count < 2) {
						struct pending_control *c = &controls[(control_rd + control_count++) & 1];
						c->n = rx_payload.length;
						memcpy(c->b, rx_payload.data, c->n);
					}
					irq_unlock(key);
					connection_tracker_event_wake();
				}
				else {
					LOG_WRN("Ignoring invalid payload length %u", rx_payload.length);
				}
			} // end of rx_payload length switch
		}
		break;
	} // end of ESB_EVENT_RX_RECEIVED
	} // end of event switch
}

/* ESB pipe addresses (base addresses big-endian; prefixes for pipes 0-7). */
static const uint8_t discovery_base_addr_0[4] = {0x62, 0x39, 0x8A, 0xF2};
static const uint8_t discovery_base_addr_1[4] = {0x28, 0xFF, 0x50, 0xB8};
static const uint8_t discovery_addr_prefix[8] = {0xFE, 0xFF, 0x29, 0x27, 0x09, 0x02, 0xB2, 0xD6};

static uint8_t base_addr_0[4], base_addr_1[4], addr_prefix[8] = {0};

int esb_initialize(bool tx)
{
	k_mutex_lock(&esb_radio_lock, K_FOREVER);
	if (handoff_stopped) { k_mutex_unlock(&esb_radio_lock); return -EBUSY; }
	/* Retire an earlier instance before starting a new configuration. */
	if (esb_initialized) {
		esb_deinitialize();
	}
	int err;

	struct esb_config config = ESB_DEFAULT_CONFIG;

	if (tx) {
		config.protocol = ESB_PROTOCOL_ESB_DPL;
		config.event_handler = event_handler;
#if defined(CONFIG_TDMA_DIAGNOSTICS)
		config.tx_capture_handler = radio_capture_record;
#endif
		config.bitrate = ESB_BITRATE_2MBPS;
		config.tx_output_power = CONFIG_RADIO_TX_POWER;
		config.retransmit_delay = RADIO_RETRANSMIT_DELAY;
		config.retransmit_count = 0; /* No retry beyond a guarded PING. */
		config.tx_mode = ESB_TXMODE_MANUAL_START;
		config.selective_auto_ack = true;
		config.use_fast_ramp_up = true;
	} else {
		config.protocol = ESB_PROTOCOL_ESB_DPL;
		config.mode = ESB_MODE_PRX;
		config.event_handler = event_handler;
#if defined(CONFIG_TDMA_DIAGNOSTICS)
		config.tx_capture_handler = radio_capture_record;
#endif
		config.tx_output_power = CONFIG_RADIO_TX_POWER;
		config.retransmit_delay = RADIO_RETRANSMIT_DELAY;
		config.selective_auto_ack = true;
		config.use_fast_ramp_up = true;
	}
#if defined(CONFIG_TDMA_DIAGNOSTICS)
	radio_capture_deinit();
#endif

	err = esb_init(&config);
	bool driver_initialized = err == 0;
#if defined(CONFIG_TDMA_DIAGNOSTICS)
	if (!err) {
		int capture_err = radio_capture_init();
		if (capture_err) {
			LOG_WRN("RADIO capture unavailable: %d", capture_err);
		}
	}
#endif

	if (!err) {
		// Read and apply RF channel from retained/NVS (stored value is encoded).
		uint8_t ch = esb_rf_channel_decode(retained->rf_channel);
		uint8_t configured_channel = ch == ESB_RF_CHANNEL_DEFAULT ? RADIO_RF_CHANNEL : ch;
		if (ch != ESB_RF_CHANNEL_DEFAULT) {
			LOG_INF("Restoring RF channel from NVS: %u", ch);
			err = esb_set_rf_channel(ch);
		} else {
			LOG_INF("Using default RF channel: %u", RADIO_RF_CHANNEL);
			err = esb_set_rf_channel(RADIO_RF_CHANNEL);
			if (retained->rf_channel != ESB_RF_CHANNEL_DEFAULT) {
				retained->rf_channel = ESB_RF_CHANNEL_DEFAULT;
				retained_update();
			}
		}
		if (!err) {
			radio_channel = configured_channel;
		}
	}

	if (!err) {
		err = esb_set_base_address_0(base_addr_0);
	}

	if (!err) {
		err = esb_set_base_address_1(base_addr_1);
	}

	if (!err) {
		err = esb_set_prefixes(addr_prefix, ARRAY_SIZE(addr_prefix));
	}

	if (err) {
		/* The driver is live after esb_init even if address setup failed. */
#if defined(CONFIG_TDMA_DIAGNOSTICS)
		radio_capture_deinit();
#endif
		if (driver_initialized) {
			esb_disable();
		}
		esb_deinitialize();
		LOG_ERR("ESB initialization failed: %d", err);
		set_status(SYS_STATUS_CONNECTION_ERROR, true);
		k_mutex_unlock(&esb_radio_lock);
		return err;
	}
	LOG_INF("ESB initialized, %sX mode", tx ? "T" : "R");
	esb_initialized = true;
	channel_wait_normal = true;
	atomic_set(&channel_redirect_pending, false);
	channel_confirmed = false;
	ping_channel_confirm_sent = false;
	esb_wom_reset();
	atomic_set(&channel_found, false);
	atomic_set(&channel_heard, false);
	ping_pending = false;
	esb_clear_time_sync_state();
	tdma_set_enabled(false);
	own_pong_seen = false;
	own_pong_time = k_uptime_get();
	++radio_session_generation;
	zc_slot_cancel();
	k_mutex_unlock(&esb_radio_lock);
	return 0;
}

void esb_deinitialize(void)
{
	k_mutex_lock(&esb_radio_lock, K_FOREVER);
	if (handoff_stopped) { k_mutex_unlock(&esb_radio_lock); return; }
	++radio_session_generation;
	zc_slot_cancel();
	pair_ack_pending = false;
	if (pairing_search_active && esb_conn_state == ESB_ST_PAIRING) {
		memset(paired_addr, 0, sizeof(paired_addr));
	}
	channel_search = false;
	channel_wait_normal = true;
	atomic_set(&channel_found, false);
	atomic_set(&channel_heard, false);
	atomic_set(&channel_redirect_pending, false);
	channel_confirmed = false;
	ping_channel_confirm_sent = false;
	esb_wom_reset();
	if (pair_provisional) {
		pair_provisional = false;
		pairing_search_active = false;
		memset(paired_addr, 0, sizeof(paired_addr));
		esb_conn_state = ESB_ST_PAIRING;
		led_result(pair_feedback, led_event_id(), LED_FAILED);
	}
	ping_pending = false;
	esb_clear_time_sync_state();
	tdma_set_enabled(false);
	if (esb_initialized) {
		esb_initialized = false;
#if defined(CONFIG_TDMA_DIAGNOSTICS)
		radio_capture_deinit();
#endif
		/* Writers cannot enqueue across this disable/init boundary. */
		esb_disable();
	}
	esb_initialized = false;
	k_mutex_unlock(&esb_radio_lock);
}

int esb_reinitialize(void)
{
	esb_deinitialize();
	k_msleep(10);
	return esb_initialize(true);
}

inline void esb_set_addr_discovery(void)
{
	memcpy(base_addr_0, discovery_base_addr_0, sizeof(base_addr_0));
	memcpy(base_addr_1, discovery_base_addr_1, sizeof(base_addr_1));
	memcpy(addr_prefix, discovery_addr_prefix, sizeof(addr_prefix));
}

inline void esb_set_addr_paired(void)
{
	// Recreate receiver address
	uint8_t addr_buffer[16] = {0};
	for (int i = 0; i < 4; i++) {
		addr_buffer[i] = paired_addr[i + 2];
		addr_buffer[i + 4] = paired_addr[i + 2] + paired_addr[6];
	}
	for (int i = 0; i < 8; i++) {
		addr_buffer[i + 8] = paired_addr[7] + i;
	}
	for (int i = 0; i < 16; i++) {
		if (addr_buffer[i] == 0x00 || addr_buffer[i] == 0x55
			|| addr_buffer[i] == 0xAA) { // Avoid invalid addresses (see nrf datasheet)
			addr_buffer[i] += 8;
		}
	}
	memcpy(base_addr_0, addr_buffer, sizeof(base_addr_0));
	memcpy(base_addr_1, addr_buffer + 4, sizeof(base_addr_1));
	memcpy(addr_prefix, addr_buffer + 8, sizeof(addr_prefix));
}

static int esb_send_pair_step(uint8_t step)
{
	tx_payload_pair.data[1] = step;
	/* One TX slot: the previous step (ACK wait and retries) may still be in flight. */
	for (int i = 0; i < 5 && !esb_is_idle(); ++i) k_msleep(1);
	int err = esb_write_payload(&tx_payload_pair);
	if (err == -ENOSPC) {
		esb_flush_tx();
		err = esb_write_payload(&tx_payload_pair);
	}
	if (err) {
		LOG_ERR("Failed to queue pairing burst step %u: %d", step, err);
		return err;
	}
	err = esb_start_tx();
	if (err) esb_flush_tx();
	return err;
}

int esb_set_pair(uint64_t addr)
{
	// Use device address as unique identifier (although it is not actually guaranteed, see datasheet)
	uint8_t buf[6];
	memcpy(buf, NRF_FICR->DEVICEADDR, sizeof(buf));
	uint8_t checksum = crc8_ccitt(0x07, buf, 6);
	if (checksum == 0) {
		checksum = 8;
	}
	if ((uint8_t)(addr >> 8) >= 16 || (addr & 0xFF) != checksum) {
		LOG_INF("Incorrect checksum");
		led_request_event(LED_OWNER_RADIO, led_request_id(), led_event_id(), LED_REJECTED);
		return -EINVAL;
	}
	esb_reset_pair();
	memcpy(paired_addr, &addr, sizeof(paired_addr));
	tracker_events_session_changed();
	LOG_INF("Paired");
	int err = sys_write(PAIRED_ID, retained->paired_addr, paired_addr, sizeof(paired_addr));
	led_request_event(LED_OWNER_RADIO, led_request_id(), led_event_id(),
		err ? LED_PARTIAL : LED_SUCCESS);
	return err;
}

void esb_pair(void)
{
	// Reset ping state when starting pairing
	ping_failures = 0;
	set_status(SYS_STATUS_CONNECTION_ERROR, false);
	connection_error_start_time = 0;
	shutdown_requested = false;
	ping_failed = false;
	ping_pending = false;
	// Reset time sync state
	esb_clear_time_sync_state();
	if (!paired_addr[0]) // zero, no receiver paired
	{
		LOG_INF("Pairing");
		esb_conn_state = ESB_ST_PAIRING;
		esb_set_addr_discovery();
		esb_initialize(true);
		//		timer_init(); // TODO: shouldn't be here!!!
		tx_payload_pair.noack = false;
		// Use device address as unique identifier (although it is not actually guaranteed, see datasheet)
		memcpy(&tx_payload_pair.data[2], NRF_FICR->DEVICEADDR, 6);
		LOG_INF("Device address: %012llX", zc_device_address());
		uint8_t checksum = crc8_ccitt(0x07, &tx_payload_pair.data[2], 6);
		if (checksum == 0) {
			checksum = 8;
		}
		LOG_INF("Checksum: %02X", checksum);
		tx_payload_pair.data[0] = checksum; // Use checksum to make sure packet is for this device
		struct led_token pairing = led_begin(LED_OWNER_RADIO, pairing_request ? pairing_request : led_request_id());
		pairing_request = 0;
		pairing_search_active = true;
		bool timeout_reported = false;
		int64_t pair_start_time = k_uptime_get();
		uint8_t pair_home = radio_channel;
		unsigned pair_index = 0;
		unsigned pair_bursts = 0;
		uint32_t pair_generation = radio_session_generation;
		for (bool pass=false; paired_addr[0] != checksum; pass=true) {
			if (pass) zc_wd_check(ZW_ESB);
			k_mutex_lock(&esb_radio_lock, K_FOREVER);
			if (!esb_initialized || radio_user_disabled
			    || pair_generation != radio_session_generation) {
				pairing_search_active = false;
				led_result(pairing, led_event_id(), LED_FAILED);
				k_mutex_unlock(&esb_radio_lock);
				return;
			}
			if (!esb_is_idle()) {
				k_mutex_unlock(&esb_radio_lock);
				k_msleep(5);
				continue;
			}
			if (pair_bursts >= 3) {
				pair_ack_pending = false;
				esb_flush_tx();
				esb_flush_rx();
				unsigned next = (pair_index + 1) % channel_candidate_count(pair_home);
				uint8_t ch = channel_candidate(pair_home, next);
				if (esb_set_rf_channel(ch) == 0) {
					radio_channel = ch;
					pair_index = next;
				}
				pair_bursts = 0;
			}
			++pair_bursts;

#if USER_SHUTDOWN_ENABLED && !ZC_NO_PEER_SHUTDOWN
			// During pairing, only use connection timeout to decide shutdown
			if (!shutdown_requested
#if CONFIG_SENSOR_USE_TCAL
				&& !sensor_tcal_get_auto_calibration()
#endif
				&& (k_uptime_get() - pair_start_time) > CONFIG_CONNECTION_TIMEOUT_DELAY) {
				LOG_WRN("Pairing timeout after %dm", CONFIG_CONNECTION_TIMEOUT_DELAY / 60000);
				shutdown_requested = sys_request_system_off() == 0;
				if (shutdown_requested && !timeout_reported) {
					led_result(pairing, led_event_id(), LED_FAILED);
					timeout_reported = true;
				}
			}
#endif
			if (paired_addr[0]) {
				LOG_INF("Incorrect checksum: %02X", paired_addr[0]);
				paired_addr[0] = 0; // Packet not for this device
			}
			esb_flush_rx();
			esb_flush_tx();
			pair_ack_pending = false; // Reset before sending

			/* The radio remains active between the three burst steps. */
			if (esb_send_pair_step(0)) {
				k_mutex_unlock(&esb_radio_lock);
				k_msleep(100);
				continue;
			}
			k_msleep(20); /* Deferred receiver registration may miss the first burst. */
			pair_ack_pending = true; // Set before step 1 which expects receiver response
			if (esb_send_pair_step(1)) {
				pair_ack_pending = false;
				k_mutex_unlock(&esb_radio_lock);
				k_msleep(100);
				continue;
			}
			k_msleep(2);
			esb_send_pair_step(2); // "acknowledge" pairing from receiver
			k_msleep(60 + (k_cycle_get_32() % 23));
			k_mutex_unlock(&esb_radio_lock);
		}
		/* Pair ACK is only an address hint. Confirm on the paired pipes before
		 * publishing success or writing either address or RF channel. */
		k_mutex_lock(&esb_radio_lock, K_FOREVER);
		if (radio_user_disabled || pair_generation != radio_session_generation
		    || paired_addr[0] != checksum) {
			pairing_search_active = false;
			led_result(pairing, led_event_id(), LED_FAILED);
			k_mutex_unlock(&esb_radio_lock);
			return;
		}
		pairing_search_active = false;
		tracker_events_session_changed();
		esb_deinitialize();
		pair_feedback = pairing;
		pair_provisional = true;
		pairing_search_active = true;
		pair_confirm_deadline = k_uptime_get() + CONFIG_CONNECTION_TIMEOUT_DELAY;
		k_mutex_unlock(&esb_radio_lock);
	}
	k_mutex_lock(&esb_radio_lock, K_FOREVER);
	if (!paired_addr[0] || radio_user_disabled) {
		k_mutex_unlock(&esb_radio_lock);
		return;
	}
	LOG_INF("Tracker ID: %u", paired_addr[1]);
	uint64_t receiver_address = 0;
	memcpy(&receiver_address, &paired_addr[2], 6);
	LOG_INF("Receiver address: %012llX", receiver_address);

	connection_set_id(paired_addr[1]);
	set_tracker_id(paired_addr[1]);

	esb_set_addr_paired();
	esb_conn_state = ESB_ST_PAIRED;
	k_mutex_unlock(&esb_radio_lock);
}

void esb_reset_pair(void)
{
	if (paired_addr[0] || esb_conn_state != ESB_ST_PAIRING) {
		esb_deinitialize(); // make sure esb is off
		esb_conn_state = ESB_ST_PAIRING;
		memset(paired_addr, 0, sizeof(paired_addr));
		tracker_events_session_changed();
		LOG_INF("Pairing requested");
	}
}

int esb_clear_pair(void)
{
	esb_reset_pair();
	int err = sys_write(PAIRED_ID, &retained->paired_addr, paired_addr, sizeof(paired_addr));
	LOG_INF("Pairing data reset");
	led_request_event(LED_OWNER_RADIO, led_request_id(), led_event_id(),
		err ? LED_PARTIAL : LED_SUCCESS);
	return err;
}

int esb_user_pair(void)
{
	pairing_request = led_request_id();
	esb_reset_pair();
	led_request_event(LED_OWNER_RADIO, pairing_request, led_event_id(), LED_ACCEPTED);
	return 0;
}

int esb_user_set_enabled(bool enabled)
{
	k_mutex_lock(&esb_radio_lock, K_FOREVER);
	int err = 0;
	if (enabled) {
		err = esb_reinitialize();
	} else {
		esb_deinitialize();
		/* Terminal radio-off also fences a queued or in-flight start. */
	}
	if (!err) radio_user_disabled = !enabled;
	k_mutex_unlock(&esb_radio_lock);
	led_maintenance_publish(LED_OWNER_RADIO, radio_user_disabled);
	led_request_event(LED_OWNER_RADIO, led_request_id(), led_event_id(),
		err ? LED_FAILED : LED_SUCCESS);
	return err;
}

void esb_process_ota_rx_queue(void)
{
	for (unsigned i = 0; i < 2; i++) {
		unsigned key = irq_lock();
		if (!control_count) { irq_unlock(key); break; }
		struct pending_control c = controls[control_rd];
		control_rd ^= 1;
		--control_count;
		irq_unlock(key);
		esb_ota_process_rx_packet(c.b,c.n);
	}
}

/* MANUAL_START can drain an already-active FIFO. Keep RX masked until the
 * successful queue operation and its PING identity and timestamps are visible. */
static int esb_queue_ping(const struct esb_payload *payload)
{
	unsigned key = irq_lock();
	int status = esb_write_payload(payload);
	if (status == 0) {
		uint64_t kernel_ticks = k_uptime_ticks();
		ping_send_time = (int64_t)k_ticks_to_ms_floor64(kernel_ticks);
		ping_ctr_sent = payload->data[2];
		ping_channel_confirm_sent = (payload->data[7] & ESB_PING_FLAG_CHANNEL_CONFIRM) != 0;
		wom_command.sent_flag = payload->data[7];
		wom_command.sent_token =
			(payload->data[7] == ESB_PING_FLAG_WOM_RESULT
			 || payload->data[7] == ESB_PING_FLAG_WOM_ERROR)
			? ((uint16_t)payload->data[10] << 8) | payload->data[11] : 0;
		ping_counter++;
		ping_failed = false;
		ping_pending = true;
	}
	irq_unlock(key);
	return status;
}

static void esb_prepare_ping(uint8_t *data)
{
	data[7] &= ~ESB_PING_FLAG_CHANNEL_CONFIRM;
	if (!channel_confirmed) {
		/* Never echo an unexecuted control while asking for channel proof. */
		data[7] = ESB_PING_FLAG_CHANNEL_CONFIRM;
		memset(data+8, 0, 4);
		data[9] = ZC_WIRE_VERSION;
	}
	// Set sequence number
	data[2] = ping_counter;
	struct esb_network_clock clock;
	if (esb_get_network_clock(&clock)) {
		uint32_t server_time_ticks = clock.receiver_ticks;
		data[3] = (server_time_ticks >> 24) & 0xFF;
		data[4] = (server_time_ticks >> 16) & 0xFF;
		data[5] = (server_time_ticks >> 8) & 0xFF;
		data[6] = server_time_ticks & 0xFF;
	} else {
		LOG_DBG("Sending PING while time not synced - attempting to re-sync");
	}
	esb_wom_prepare_ping(data);
	if (data[7] == ESB_PONG_FLAG_NORMAL && !channel_wait_normal && own_pong_seen && !esb_ota_is_active()) {
		zc_serial_ping(tdma_get_config_epoch(), data+8);
#ifdef ZC_BOARD_BL702S
		if (data[8] == ZC_SERIAL_MAGIC && !data[10])
			data[11] = ZC_POWER_CAP;
#endif
	}
	// Calculate crc8 checksum over first 12 bytes
	uint8_t crc_calc = crc8_ccitt(0x07, data, ESB_PING_LEN - 1);
	data[ESB_PING_LEN - 1] = crc_calc;
}

uint8_t zc_data_id(void)
{
	return !handoff_stopped && !radio_user_disabled && esb_initialized && channel_confirmed &&
	       own_pong_seen && !ping_pending && !channel_wait_normal && !channel_search &&
	       !atomic_get(&channel_redirect_pending) && esb_conn_state == ESB_ST_PAIRED ? tracker_id : UINT8_MAX;
}

int esb_write(uint8_t *data, bool no_ack, size_t n)
{
	if (!data || n < 2 || n > ZC_BODY_MAX) return -EMSGSIZE;
	if (data[1] != tracker_id) return -EINVAL;
	if (no_ack) {
		struct zc_tx_plan p;
		int err = zc_tx_plan(n,&p);
		if (!err && p.cap < n) return -EMSGSIZE;
		if (!err) err = zc_slot_wait(&p);
		return err ? err : zc_tx_submit(&p,data,n);
	}
	/* Reliable service frames never share the pose staging buffer. */
	if (k_mutex_lock(&esb_radio_lock,K_NO_WAIT)) return -EBUSY;
	uint8_t id = zc_data_id();
	int err = -EBUSY;
	if (id < 16 && esb_is_idle()) {
		struct esb_payload pkt = {.length=n,.pipe=1+id%7};
		memcpy(pkt.data,data,n);
		err=esb_write_payload(&pkt);
		if (!err && (err=esb_start_tx())) esb_flush_tx();
	}
	k_mutex_unlock(&esb_radio_lock);
	return err;
}

int esb_write_ping(uint8_t *data, bool force_resync)
{
	uint32_t session = radio_session_generation;
#ifdef ZC_BOARD_BL702S
	zc_power_prepare_ping();
#endif
	/* Every resync path disables TDMA first, so the window check below
	 * returns UNAVAILABLE and the PING goes out at once. With a schedule
	 * the PING must stay inside its guard window. */
	ARG_UNUSED(force_resync);
	if (tdma_wait_for_ping_window() == TDMA_PING_DEFERRED) return -EAGAIN;
	if (k_mutex_lock(&esb_radio_lock,K_NO_WAIT)) return -EBUSY;
	int err = -EAGAIN;
	if (!handoff_stopped && !radio_user_disabled && esb_initialized && session == radio_session_generation &&
	    esb_conn_state != ESB_ST_PAIRING && esb_is_idle()) {
		struct esb_payload pkt = {.length=ESB_PING_LEN,.pipe=1+tracker_id%7};
		esb_prepare_ping(data);
		memcpy(pkt.data,data,ESB_PING_LEN);
		err = esb_queue_ping(&pkt);
		if (!err && (err=esb_start_tx())) { ping_pending=false; esb_flush_tx(); }
		if (!err) tdma_ping_started();
	}
	k_mutex_unlock(&esb_radio_lock);
	return err;
}

/* BL702-PORT: OTA handoff. Waits (bounded) for an idle, confirmed link, then
 * stops the driver for good unless zc_radio_resume() follows. */
int zc_radio_stop(uint32_t deadline, uint8_t *rf, uint8_t addr[5])
{
	if (!rf || !addr) return -EINVAL;
	while ((int32_t)(deadline-(uint32_t)zc_time_us()) > 0) {
		if (!k_mutex_lock(&esb_radio_lock,K_NO_WAIT)) {
			unsigned key = irq_lock();
			int err = zc_data_id() >= 16 || control_count ? -EAGAIN :
				zc_driver_stop(1+tracker_id%7,rf,addr);
			if (!err) { handoff_stopped=true; zc_wd_radio_stopped(true); }
			irq_unlock(key);
			k_mutex_unlock(&esb_radio_lock);
			if (!err) { zc_slot_cancel(); return 0; }
			if (err != -EBUSY && err != -EAGAIN) return err;
		}
		k_msleep(1);
	}
	return -ETIMEDOUT;
}
void zc_radio_resume(void)
{
	unsigned key = irq_lock();
	zc_driver_resume();
	handoff_stopped=false;
	zc_wd_radio_stopped(false);
	irq_unlock(key);
	zc_slot_cancel();
}

/* Called only by the connection TX owner, never by an ISR/second producer.
 * Returns true while ordinary producer work must yield to rendezvous. */
bool esb_channel_search_poll(bool blocked)
{
	static int64_t ping_warning_at;
	static uint32_t ping_warning_session;

	k_mutex_lock(&esb_radio_lock, K_FOREVER);
	if (handoff_stopped) { k_mutex_unlock(&esb_radio_lock); return true; }
	if (pair_provisional && k_uptime_get() >= pair_confirm_deadline) {
		esb_deinitialize(); /* Roll back the RAM-only identity and feedback. */
		pairing_search_active = false;
		k_mutex_unlock(&esb_radio_lock);
		return true;
	}
	if (ping_warning_session != radio_session_generation) {
		ping_warning_session = radio_session_generation;
		ping_warning_at = 0;
	}
	if (!esb_initialized || esb_conn_state == ESB_ST_PAIRING) {
		ping_warning_at = 0;
		k_mutex_unlock(&esb_radio_lock);
		return false;
	}
	blocked |= esb_ota_is_active() || control_count != 0;
	if (blocked && !atomic_get(&channel_found)) {
		/* Holds freeze retunes, not same-channel proof. Keep an outstanding
		 * proof PING alive until the peer can reply. */
		unsigned key = irq_lock();
		if (atomic_get(&channel_redirect_pending)) {
			/* An advertisement held across another channel owner's exchange
			 * must be re-probed, not replayed as a deferred retune. */
			atomic_set(&channel_redirect_pending, false);
			ping_pending = false;
		}
		irq_unlock(key);
		int64_t now = k_uptime_get();
		search_deadline = now + 300;
		search_probe_at = now + 80;
		k_mutex_unlock(&esb_radio_lock);
		return false;
	}
	if (atomic_get(&channel_found)) {
		uint8_t stored = retained->rf_channel;
		uint8_t configured = esb_rf_channel_decode(stored);
		if (configured == ESB_RF_CHANNEL_DEFAULT) {
			configured = RADIO_RF_CHANNEL;
		}
		/* Do not reinterpret an explicit same-channel setting on startup.
		 * Only pairing or an automatic relocation chooses a new encoding. */
		if (channel_confirmed && (pair_provisional || configured != radio_channel)) {
			stored = radio_channel == RADIO_RF_CHANNEL
				? ESB_RF_CHANNEL_DEFAULT : esb_rf_channel_encode(radio_channel);
		}
		int address_error = 0;
		if (pair_provisional) {
			address_error = sys_write(PAIRED_ID, retained->paired_addr, paired_addr, sizeof(paired_addr));
		}
		int channel_error = 0;
		if (channel_confirmed && retained->rf_channel != stored) {
			channel_error = sys_write(RF_CHANNEL_ID, &retained->rf_channel, &stored, sizeof(stored));
			if (channel_error < 0) {
				LOG_WRN("Recovered channel persistence failed: %d", channel_error);
			}
		}
		if (pair_provisional) {
			pair_provisional = false;
			pairing_search_active = false;
			led_result(pair_feedback, led_event_id(),
				address_error || channel_error ? LED_PARTIAL : LED_SUCCESS);
			LOG_INF("Pairing confirmed on channel %u", radio_channel);
		}
		atomic_set(&channel_found, false);
		channel_search = false;
		channel_wait_normal = false;
		atomic_set(&channel_heard, false);
		ping_warning_at = 0;
		set_status(SYS_STATUS_CONNECTION_ERROR, false);
		connection_error_start_time = 0;
		shutdown_requested = false;
		ping_success_streak = 0;
		k_mutex_unlock(&esb_radio_lock);
		return false;
	}
	/* PONG RX updates own_pong_time in IRQ context. Sample it with the
	 * clock so a newer PONG cannot wrap the unsigned age into a false loss. */
	unsigned age_key = irq_lock();
	int64_t now = k_uptime_get();
	uint32_t lost_ms = (uint32_t)((uint32_t)now - own_pong_time);
	irq_unlock(age_key);
	if (!channel_search && !channel_wait_normal && !atomic_get(&channel_redirect_pending)
	    && ping_failures < 3 && lost_ms < 4500) {
		ping_warning_at = 0;
		k_mutex_unlock(&esb_radio_lock);
		return false;
	}
	/* Fast probes replace ping_send_time: retain legacy loss accounting
	 * independently of their cadence, including configured shutdown. */
	uint32_t missed = lost_ms / get_ping_interval_ms();
	if (missed > ping_failures) {
		ping_failures = missed;
	}
	/* Search probes refresh ping_send_time, so neither callback failures nor
	 * pending-PONG timeouts reliably report sustained loss. This owner reports
	 * progress by elapsed time, including counter jumps and a busy radio. */
	if (ping_failures >= 3 && now >= ping_warning_at) {
		LOG_WRN("Ping failed, total failures: %u", ping_failures);
		ping_warning_at = now + 10000;
	}
	if (ping_failures >= TX_ERROR_THRESHOLD && connection_error_start_time == 0) {
		connection_error_start_time = now;
		esb_conn_state = ESB_ST_RECOVERING;
		set_status(SYS_STATUS_CONNECTION_ERROR, true);
	}
	/* MANUAL_START drains the FIFO: only idle + locked admission permits
	 * changing physical channel. No queued pose or OTA frame crosses it. */
	if (!esb_is_idle()) {
		k_mutex_unlock(&esb_radio_lock);
		return channel_search || channel_wait_normal || atomic_get(&channel_redirect_pending);
	}
	drop_failed_tx_payload_if_pending();
	if (!channel_search) {
		search_home = radio_channel;
		search_index = 0;
		unsigned key = irq_lock();
		if (!channel_wait_normal) {
			/* Each channel needs a fresh confirmation. */
			channel_confirmed = false;
		}
		channel_search = true;
		channel_wait_normal = true;
		atomic_set(&channel_heard, false);
		atomic_set(&channel_found, false);
		ping_pending = false;
		irq_unlock(key);
		search_deadline = now + 240 + (k_cycle_get_32() % 61);
		search_probe_at = now;
		esb_flush_tx();
		esb_flush_rx();
		esb_clear_time_sync_state();
		tdma_set_enabled(false);
	}
	if (atomic_get(&channel_redirect_pending)) {
		unsigned key = irq_lock();
		uint8_t target = channel_redirect;
		ping_pending = false;
		atomic_set(&channel_found, false);
		atomic_set(&channel_heard, false);
		channel_confirmed = false;
		irq_unlock(key);
		esb_flush_tx();
		esb_flush_rx();
		esb_clear_time_sync_state();
		tdma_set_enabled(false);
		if (esb_set_rf_channel(target) != 0) {
			/* Keep the redirect pending; never publish a failed tune. */
			k_mutex_unlock(&esb_radio_lock);
			return true;
		}
		key = irq_lock();
		radio_channel = target;
		atomic_set(&channel_redirect_pending, false);
		irq_unlock(key);
		search_deadline = now + 300;
		search_probe_at = now;
	}
	if (now >= search_deadline) {
		/* A valid own NORMAL keeps this candidate while sync converges. */
		/* Invalidate the old outstanding probe atomically with the final
		 * RX result check; a late ISR must never confirm the next channel. */
		unsigned key = irq_lock();
		bool heard = atomic_get(&channel_heard) || atomic_get(&channel_found);
		atomic_set(&channel_heard, false);
		if (!heard) {
			ping_pending = false;
			channel_confirmed = false;
		}
		irq_unlock(key);
		if (heard) {
			search_deadline = now + 1000;
		} else {
			uint8_t next_index = (search_index + 1) % channel_candidate_count(search_home);
			uint8_t candidate = channel_candidate(search_home, next_index);
			esb_flush_tx();
			esb_flush_rx();
			if (esb_set_rf_channel(candidate) == 0) {
				radio_channel = candidate;
				search_index = next_index;
			}
			esb_clear_time_sync_state();
			tdma_set_enabled(false);
			search_deadline = now + 240 + (k_cycle_get_32() % 61);
			search_probe_at = now;
		}
	}
	if (now >= search_probe_at) {
		uint8_t ping[ESB_PING_LEN] = {ESB_PING_TYPE};
		ping[1] = tracker_id;
		ping[7] = esb_get_ping_ack_flag();
		esb_get_ping_request_data(&ping[8]);
		search_probe_at = now + 80 + (k_cycle_get_32() % 23);
		k_mutex_unlock(&esb_radio_lock);
		(void)esb_write_ping(ping, true);
		return true;
	}
	k_mutex_unlock(&esb_radio_lock);
	return true;
}

void esb_channel_control_begin(void)
{
	k_mutex_lock(&esb_radio_lock, K_FOREVER);
}

void esb_channel_control_end(void)
{
	connection_request_ping_resync();
	k_mutex_unlock(&esb_radio_lock);
}

bool esb_ready(void)
{
	return esb_initialized && esb_conn_state != ESB_ST_PAIRING;
}

void esb_led_connection_facts(struct led_connection_facts *facts)
{
	unsigned key = irq_lock();
	facts->healthy = esb_initialized && esb_conn_state == ESB_ST_PAIRED && own_pong_seen
		&& !esb_ota_is_active() && !channel_search && !channel_wait_normal && ping_failures < 3
		&& (uint32_t)(k_uptime_get_32() - own_pong_time) < 4500;
	facts->radio_required = !radio_user_disabled;
	facts->paired = paired_addr[0] != 0 && !pair_provisional;
	facts->pairing = pairing_search_active;
	irq_unlock(key);
}

uint8_t esb_get_ping_ack_flag(void)
{
	if (!channel_confirmed) {
		return ESB_PING_FLAG_CHANNEL_CONFIRM;
	}
#if CONFIG_CONNECTION_RAW_COLLECTION
	/* A metadata PONG can replace the normal confirmation of a prior
	 * control command; acknowledge its token before that older flag. */
	if (metadata_echo_pending) {
		return ESB_PONG_FLAG_DATA_COLLECT_METADATA;
	}
#endif
	if (wom_command.response_pending) {
		return wom_command.result_flag;
	}
	if (!esb_remote_command_supported(received_remote_command)) {
		return ESB_PONG_FLAG_NORMAL;
	}
	if (acked_remote_command != ESB_PONG_FLAG_NORMAL) {
		return acked_remote_command;
	}
	if (received_remote_command != ESB_PONG_FLAG_NORMAL) {
		return received_remote_command;
	}
	return ESB_PONG_FLAG_NORMAL;
}
void esb_get_ping_request_data(uint8_t out[4])
{
	unsigned key = irq_lock();
	uint8_t flag = esb_get_ping_ack_flag();
	memset(out, 0, 4);
	if (flag == ESB_PONG_FLAG_TEST_MODE_ON) {
		uint16_t tps = test_mode_get_target_tps();
		out[0] = (uint8_t)(tps >> 8);
		out[1] = (uint8_t)tps;
#if CONFIG_CONNECTION_RAW_COLLECTION
	} else if (flag == ESB_PONG_FLAG_DATA_COLLECT_BATCH_ON) {
		out[0] = (uint8_t)connection_get_data_collection_batch_rate();
	} else if (flag == ESB_PONG_FLAG_DATA_COLLECT_METADATA) {
		out[0] = received_metadata_mask;
		out[1] = received_metadata_chunk;
		out[2] = (uint8_t)(received_metadata_token >> 8);
		out[3] = (uint8_t)received_metadata_token;
#endif
	} else if (flag == ESB_PING_FLAG_WOM_RESULT
	           || flag == ESB_PING_FLAG_WOM_ERROR) {
		out[0] = wom_command.result >> 8;
		out[1] = wom_command.result;
		out[2] = wom_command.cached_token >> 8;
		out[3] = wom_command.cached_token;
	}
	irq_unlock(key);
}

static uint32_t esb_project_network_ticks(
	uint32_t local, uint32_t reference, uint32_t offset, int32_t skew_ppb
)
{
	uint32_t elapsed = local - reference;
	int64_t correction = (int64_t)skew_ppb * elapsed / 1000000000LL;
	/* Keep the receiver's low32 epoch; zero is a valid synchronized tick. */
	return local + offset + (uint32_t)correction;
}

bool esb_get_status_clock(uint32_t *local_ticks, uint32_t *network_ticks)
{
	/* ESB RX publishes these fields in interrupt context. Capture the kernel
	 * timestamp and all eligibility/estimator state together; do the 64-bit
	 * conversions and skew arithmetic after releasing the interrupt lock. */
	unsigned key = irq_lock();
	uint64_t kernel_ticks = k_uptime_ticks();
	bool synced = server_time_synced && esb_conn_state == ESB_ST_PAIRED
		&& !channel_wait_normal && !atomic_get(&channel_redirect_pending)
		&& get_status(SYS_STATUS_CONNECTION_ERROR) == 0;
	int64_t max_age_ms = tdma_status_clock_max_age_ms();
	int64_t last_sync_ms = g_last_sync_timestamp;
	uint32_t offset = sync_filter.offset;
	uint32_t reference_ticks = sync_filter.last_local_ticks;
	int32_t skew_ppb = sync_filter.skew_ppb;
	irq_unlock(key);

	uint32_t local = (uint32_t)net_ticks_from_kernel64(kernel_ticks);
	*local_ticks = local;
	*network_ticks = local;
	int64_t age_ms = (int64_t)k_ticks_to_ms_floor64(kernel_ticks) - last_sync_ms;
	if (!synced || max_age_ms < 0 || age_ms < 0 || age_ms > max_age_ms) {
		return false;
	}

	*network_ticks = esb_project_network_ticks(local, reference_ticks, offset, skew_ppb);
	return true;
}

bool esb_get_network_clock(struct esb_network_clock *clock)
{
	unsigned key = irq_lock();
	uint64_t kernel_ticks = k_uptime_ticks();
	bool synced = server_time_synced;
	int64_t last_sync_ms = g_last_sync_timestamp;
	uint32_t offset = sync_filter.offset;
	uint32_t reference_ticks = sync_filter.last_local_ticks;
	int32_t skew_ppb = sync_filter.skew_ppb;
	irq_unlock(key);

	int64_t age_ms = (int64_t)k_ticks_to_ms_floor64(kernel_ticks) - last_sync_ms;
	if (!synced || age_ms < 0) {
		return false;
	}
	if (age_ms > TIME_SYNC_TIMEOUT_MS) {
		bool expired = false;
		key = irq_lock();
		if (server_time_synced && g_last_sync_timestamp == last_sync_ms) {
			server_time_synced = false;
			expired = true;
		}
		irq_unlock(key);
		if (expired) {
			zc_slot_cancel();
			LOG_WRN("Time sync timeout: %lld ms since last sync, clearing sync state", (long long)age_ms);
		}
		return false;
	}
	uint32_t local = (uint32_t)net_ticks_from_kernel64(kernel_ticks);
	clock->receiver_ticks = esb_project_network_ticks(local, reference_ticks, offset, skew_ppb);
	clock->skew_ppb = skew_ppb;
	clock->local_kernel_ticks = kernel_ticks;
	clock->sync_age_ms = age_ms;
	return true;
}

int64_t esb_get_sync_age_ms(void)
{
	struct esb_network_clock clock;
	return esb_get_network_clock(&clock) ? clock.sync_age_ms : -1;
}

static void esb_thread(void)
{
#if CONFIG_CONNECTION_OVER_HID
	int64_t start_time = k_uptime_get();
#endif

	/* Register ESB thread with watchdog */
	if (watchdog_register_thread(WDT_CHANNEL_ESB, 0) < 0) {
		LOG_ERR("ESB watchdog registration failed");
		sys_reboot(SYS_REBOOT_COLD);
		return;
	}

	/* BL702-PORT: the v2 pairing lives under its own NVS ID. Retained RAM from
	 * an older image may still hold a v1 address: storage wins. */
	sys_read(PAIRED_ID, paired_addr, sizeof(paired_addr));
	if (paired_addr[1] >= 16) memset(paired_addr, 0, sizeof paired_addr);
	if (memcmp(retained->paired_addr, paired_addr, sizeof paired_addr)) {
		memcpy(retained->paired_addr, paired_addr, sizeof paired_addr);
		retained_update();
	}

	clock_init_external_async();

	while (1) {
#if CONFIG_CONNECTION_OVER_HID
		if (!radio_user_disabled && esb_conn_state == ESB_ST_PAIRING && get_status(SYS_STATUS_USB_CONNECTED) == false
			&& k_uptime_get() - 750 > start_time) // only automatically enter pairing while not
												  // potentially communicating by usb
#else
		if (!radio_user_disabled && esb_conn_state == ESB_ST_PAIRING)
#endif
		{
			esb_pair();
			k_mutex_lock(&esb_radio_lock, K_FOREVER);
			if (!radio_user_disabled && paired_addr[0] && esb_conn_state != ESB_ST_PAIRING) {
				esb_initialize(true);
			}
			k_mutex_unlock(&esb_radio_lock);
		}
		// Check for shutdown timeout if connection errors persist
		if (ping_failures >= TX_ERROR_THRESHOLD && !test_mode_get()) {
#if CONFIG_CONNECTION_OVER_HID
			// only raise error while not potentially communicating by usb
			if (get_status(SYS_STATUS_CONNECTION_ERROR) == false && get_status(SYS_STATUS_USB_CONNECTED) == false && get_status(SYS_STATUS_CALIBRATION_RUNNING) == false)
#else
			if (get_status(SYS_STATUS_CONNECTION_ERROR) == false && get_status(SYS_STATUS_CALIBRATION_RUNNING) == false)
#endif
				set_status(SYS_STATUS_CONNECTION_ERROR, true);
#if USER_SHUTDOWN_ENABLED && !ZC_NO_PEER_SHUTDOWN
			if (!shutdown_requested && connection_error_start_time > 0
#if CONFIG_SENSOR_USE_TCAL
				&& !sensor_tcal_get_auto_calibration()
#endif
				&& k_uptime_get() - connection_error_start_time
					   > CONFIG_CONNECTION_TIMEOUT_DELAY && get_status(SYS_STATUS_CALIBRATION_RUNNING) == false) // shutdown if receiver is not detected and not in calibrating
			{
				LOG_WRN("No response from receiver in %dm", CONFIG_CONNECTION_TIMEOUT_DELAY / 60000);
				shutdown_requested = sys_request_system_off() == 0;
			}
#endif
		}
		int64_t now_idle = k_uptime_get();
		esb_wom_process();

		bool command_pending = (channel_confirmed) && !atomic_get(&channel_redirect_pending)
			&& received_remote_command != ESB_PONG_FLAG_NORMAL
#if CONFIG_CONNECTION_RAW_COLLECTION
			&& received_remote_command != ESB_PONG_FLAG_DATA_COLLECT_METADATA
#endif
			&& !(remote_command_rejected && !esb_remote_command_supported(received_remote_command))
			&& remote_command_receive_time > 0;
		if (command_pending) {
			if (received_remote_command == ESB_PONG_FLAG_TEST_MODE_ON) {
				command_pending = acked_remote_command != ESB_PONG_FLAG_TEST_MODE_ON
					|| received_test_rate_tps != acked_test_rate_tps;
#if CONFIG_CONNECTION_RAW_COLLECTION
			} else if (received_remote_command == ESB_PONG_FLAG_DATA_COLLECT_BATCH_ON) {
				command_pending = acked_remote_command != ESB_PONG_FLAG_DATA_COLLECT_BATCH_ON
					|| received_batch_rate_hz != acked_batch_rate_hz;
#endif
			} else {
				command_pending = received_remote_command != acked_remote_command;
			}
		}
		if (command_pending) {
			if (now_idle - remote_command_receive_time >= 100) {
				unsigned key = irq_lock();
				uint8_t executing_command = received_remote_command;
				uint32_t executing_generation = remote_command_generation;
				executing_shutdown_generation = executing_generation;
				if (executing_command == ESB_PONG_FLAG_TEST_MODE_ON) executing_test_rate_tps = received_test_rate_tps;
#if CONFIG_CONNECTION_RAW_COLLECTION
				else if (executing_command == ESB_PONG_FLAG_DATA_COLLECT_BATCH_ON) executing_batch_rate_hz = received_batch_rate_hz;
#endif
				else if (executing_command == ESB_PONG_FLAG_SET_CHANNEL) executing_channel_value = received_channel_value;
				irq_unlock(key);
				int err = esb_remote_command_execute(executing_command);
				key = irq_lock();
				if (executing_generation == remote_command_generation) {
					/* A batch rate refusal is final for this request. The PING
					 * still echoes the actual rate, never the rejected rate. */
					bool consumed = err == 0 || (executing_command == ESB_PONG_FLAG_DATA_COLLECT_BATCH_ON && err == -EBUSY);
					remote_command_rejected = !consumed;
					if (consumed) {
						acked_remote_command = executing_command;
						if (executing_command == ESB_PONG_FLAG_TEST_MODE_ON) acked_test_rate_tps = executing_test_rate_tps;
#if CONFIG_CONNECTION_RAW_COLLECTION
						else if (executing_command == ESB_PONG_FLAG_DATA_COLLECT_BATCH_ON) acked_batch_rate_hz = executing_batch_rate_hz;
#endif
					}
				}
				irq_unlock(key);
			}
		}

		esb_ping_timeout(now_idle);

		zc_wd_check(ZW_ESB);

		k_msleep(100);
	}
}

void zc_esb_conn_dump(void)
{
	tdma_print_stats();
	printk("  radio v2 paired %u confirmed %u sync %u channel %u ping failures %u\n",
	       esb_conn_state == ESB_ST_PAIRED, channel_confirmed, server_time_synced, radio_channel,
	       (unsigned)ping_failures);
}
