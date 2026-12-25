#include "globals.h"
#include "system/system.h"
#include "system/battery_tracker.h"
#include "system/test_mode.h"
#include "system/wom_timeout.h"
#include "sensor/sensor.h"
#include "sensor/calibration/calibration.h"
#if CONFIG_SENSOR_USE_MAGNETOMETER
#include "sensor/calibration/online_mag.h"
#endif
#include "system/led.h"
#if CONFIG_VQF_BENCH
#include "sensor/fusion/vqf/vqf.h"
#endif
#include "sensor/diagnostics.h"
#include "zc_serial.h"
#include "zc_duration.h"
#include "connection/esb.h"
#include "connection/connection.h"
#include "connection/channel_control.h"
#include "connection/tdma.h"
#if defined(CONFIG_TDMA_DIAGNOSTICS)
#include "connection/radio_capture.h"
#endif
#include "build_defines.h"
#include "zc_link.h"
#include "parse_args.h"
#include "zephyr/sys/printk.h"
#if CONFIG_SENSOR_USE_TCAL
#include "sensor/calibration/tcal_runtime.h"
#endif
#if CONFIG_THREAD_ANALYZER
#include <zephyr/debug/thread_analyzer.h>
#endif
#if CONFIG_CUSTOMER_INFO
#include "system/customer_info.h"
#endif
#if CONFIG_SENSOR_TCAL_HEATED
#include "sensor/calibration/tcal_heated.h"
#include "util.h"
#include <errno.h>
#endif

#define USB_EXISTS 0
#if CONFIG_USB_DEVICE_STACK_NEXT
#undef USB_EXISTS
#define USB DT_NODELABEL(zephyr_udc0)
#define USB_EXISTS (DT_NODE_HAS_STATUS(USB, okay) && CONFIG_UART_CONSOLE && \
	DT_NODE_HAS_COMPAT(DT_CHOSEN(zephyr_console), zephyr_cdc_acm_uart))
#endif

#if CONFIG_USE_DANGOFBT_CONSOLE
#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/sys/reboot.h>

#include <string.h>
#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <errno.h>
#include <limits.h>

LOG_MODULE_REGISTER(console, LOG_LEVEL_INF);


#define CONSOLE_RESET_CONFIRM_MS 10000
static volatile bool console_reset_armed;
static int64_t console_reset_deadline;

/* Both transports feed the same worker. A new terminal session retires
 * queued commands and any destructive-action confirmation. */
struct console_line_message {
	uint32_t session;
	char line[ZC_SERIAL_LINE];
};
K_MSGQ_DEFINE(console_lines, sizeof(struct console_line_message), 2, 4);
static volatile uint32_t session;
static uint32_t command_session;

void zc_console_new_session(void)
{
	unsigned key = irq_lock();
	++session;
	console_reset_armed = false;
	irq_unlock(key);
}

bool zc_console_enqueue(const char *line)
{
	struct console_line_message message = {.session = session};
	size_t n = strlen(line);
	if (n >= sizeof(message.line)) return false;
	memcpy(message.line, line, n + 1);
	return k_msgq_put(&console_lines, &message, K_NO_WAIT) == 0;
}

#define DFU_EXISTS (CONFIG_BUILD_OUTPUT_UF2 || CONFIG_BOARD_HAS_NRF5_BOOTLOADER || CONFIG_BOOTLOADER_MCUBOOT)
#define ADAFRUIT_BOOTLOADER (CONFIG_BUILD_OUTPUT_UF2 && !CONFIG_BOOTLOADER_MCUBOOT)

#if DT_NODE_HAS_STATUS(DT_NODELABEL(mag), okay)
#define SENSOR_MAG_EXISTS true
#endif

#if CONFIG_SENSOR_USE_SENS_CALIBRATION
#define SENS_CAL_DEFAULT_REVOLUTIONS CONFIG_SENSOR_SENS_REV
#define SENS_CAL_MAX_REVOLUTIONS     100
#endif

#define CONSOLE_BUTTON_EXISTS DT_NODE_HAS_PROP(DT_ALIAS(sw0), gpios)

static const char *meows[] = {
	"Mew", "Meww", "Meow", "Meow meow", "Mrrrp", "Mrrf", "Mreow", "Mrrrow", "Mrrr", "Purr",
	"mew", "meww", "meow", "meow meow", "mrrrp", "mrrf", "mreow", "mrrrow", "mrrr", "purr",
};

static const char *meow_punctuations[] = {".", "?", "!", "-", "~", ""};

static const char *meow_suffixes[]
	= {" :3", " :3c", " ;3", " ;3c", " x3", " x3c", " X3", " X3c", " >:3", " >:3c", " >;3", " >;3c", ""};

int console_serial_start(void)
{
	printk(FW_STRING);
	printk("Type 'help' for tracker commands.\n");
	return 0;
}

static void console_reset_cancel(void)
{
	console_reset_armed = false;
}

static bool console_reset_confirm(void)
{
	unsigned key = irq_lock();
	int64_t now = k_uptime_get();
	bool confirmed = command_session == session && console_reset_armed && now < console_reset_deadline;
	console_reset_armed = command_session == session && !confirmed;
	console_reset_deadline = now + CONSOLE_RESET_CONFIRM_MS;
	irq_unlock(key);
	if (!confirmed) {
		printk("Reset clears pairing, sensor calibration, and battery calibration. "
		       "Repeat 'reset all' within 10 seconds to confirm; any other submitted line cancels.\n");
	}
	return confirmed;
}

static void print_board(void)
{
#if USB_EXISTS
	printk(CONFIG_DANGOFBT_USB_DEVICE_PRODUCT "\n");
#endif
	printk(FW_STRING);
	printk("Repo: %s | Branch: %s\n", FW_GIT_REPO_URL, FW_GIT_BRANCH);

	printk("\nBoard: " CONFIG_BOARD "\n");
	printk("SOC: " CONFIG_SOC "\n");
	printk("Target: " CONFIG_BOARD_TARGET "\n");
}

static void print_sens_calibration_info(void)
{
#if CONFIG_SENSOR_USE_SENS_CALIBRATION
	// Display Gyro sensitivity
	float scale_x = retained->gyroSensScale[0];
	float scale_y = retained->gyroSensScale[1];
	float scale_z = retained->gyroSensScale[2];

	// Calculate the approximate input degrees difference based on the stored scale factor
	// degrees = (1.0 - (1.0 / scale)) * 360.0 * number of revolutions
	float deg_x = (1.0f - (1.0f / scale_x)) * (360.0f * CONFIG_SENSOR_SENS_REV);
	float deg_y = (1.0f - (1.0f / scale_y)) * (360.0f * CONFIG_SENSOR_SENS_REV);
	float deg_z = (1.0f - (1.0f / scale_z)) * (360.0f * CONFIG_SENSOR_SENS_REV);

	printk(
		"Gyroscope sensitivity (degrees diff over %u rev): %.3f %.3f %.3f\n",
		(int)CONFIG_SENSOR_SENS_REV,
		(double)deg_x,
		(double)deg_y,
		(double)deg_z
	);
	printk(
		"Gyroscope sensitivity scale: %.5f %.5f %.5f\n",
		(double)scale_x,
		(double)scale_y,
		(double)scale_z
	);
#endif
}

static void print_sensor_identity(void)
{
	printk("IMU: %s\n", (retained->imu_addr & 0x7F) != 0x7F ? sensor_get_sensor_imu_name() : "Not searching");
	if (retained->imu_reg != 0xFF) {
		printk("Interface: %s\n", (retained->imu_reg & 0x80) ? "SPI" : "I2C");
	}
	printk("Address: 0x%02X%02X\n", retained->imu_addr, retained->imu_reg);

#if CONFIG_SENSOR_USE_MAGNETOMETER
	printk(
		"\nMagnetometer: %s (%s)\n",
		(retained->mag_addr & 0x7F) != 0x7F ? sensor_get_sensor_mag_name() : "Not searching",
		sensor_get_mag_enabled() ? "enabled" : "disabled"
	);
	if (retained->mag_reg != 0xFF) {
		const char *mag_interface;
		if (retained->mag_addr & 0x80) {
			// External magnetometer (via IMU I2CM or passthrough)
			if (retained->imu_reg & 0x80) {
				mag_interface = "EXT (SPI IMU I2CM)";
			} else {
				mag_interface = "I2C (passthrough)";
			}
		} else {
			mag_interface = (retained->mag_reg & 0x80) ? "SPI" : "I2C";
		}
		printk("Interface: %s\n", mag_interface);
	}
	printk("Address: 0x%02X%02X\n", retained->mag_addr, retained->mag_reg);
#else
	printk("\nMagnetometer: unavailable in this firmware\n");
#endif
}

static void print_odr_summary_line(void)
{
	float gyro_hz = sensor_get_gyro_odr();
	float accel_hz = sensor_get_accel_odr();
	float mag_hz = sensor_get_mag_odr();
	float fusion_hz = sensor_get_fusion_rate();

	if (mag_hz > 0.0f) {
		printk(
			"\nODR: gyro %.1fHz / accel %.1fHz / mag %.1fHz | fusion %.1fHz\n",
			(double)gyro_hz,
			(double)accel_hz,
			(double)mag_hz,
			(double)fusion_hz
		);
	} else {
		printk(
			"\nODR: gyro %.1fHz / accel %.1fHz / mag n/a | fusion %.1fHz\n",
			(double)gyro_hz,
			(double)accel_hz,
			(double)fusion_hz
		);
	}
}

#if CONFIG_SENSOR_USE_MAGNETOMETER
static void print_mag_calibration_status(void)
{
	struct online_mag_diagnostics status;
	sensor_calibration_online_mag_diagnostics(&status);
#if ZC_DIAGNOSTICS
	printk("Online mag debug: %s (runtime only)\n", sensor_calibration_get_online_mag_debug() ? "on" : "off");
#endif
	printk(
		"Calibration: %s (live, norm_cv=%.3f)\n",
		status.trial ? "trial" : (status.has_model ? "active" : "none"),
		(double)sensor_calibration_get_mag_quality()
	);
	if (!sensor_calibration_get_online_mag_enabled()) {
		printk("Online: disabled\n");
		return;
	}
	float dir_bias;
	int samples = sensor_calibration_online_mag_status(&dir_bias);
	static const char *const phases[] = {
		[TRAINING] = "collecting",
		[FREEZE_REQUESTED] = "freeze-requested",
		[FROZEN] = "fitting",
		[VALIDATION_READY] = "validation-ready",
		[VALIDATING] = "validating",
		[PROBATION] = "probation",
		[CONFIRMATION_READY] = "confirmation-ready",
	};
	static const char *const outcomes[] = {
		[ONLINE_MAG_NONE] = "pending",
		[ONLINE_MAG_UNCHANGED] = "unchanged",
		[ONLINE_MAG_ENVIRONMENT] = "environment-reference",
		[ONLINE_MAG_UPDATED] = "calibration-updated",
		[ONLINE_MAG_REJECTED] = "rejected",
	};
	static const char *const rejections[] = {
		[ONLINE_MAG_REJECT_NONE] = "none",
		[ONLINE_MAG_REJECT_FIT] = "fit",
		[ONLINE_MAG_REJECT_RADIAL] = "radial",
		[ONLINE_MAG_REJECT_DIP] = "dip",
		[ONLINE_MAG_REJECT_COVERAGE] = "coverage",
		[ONLINE_MAG_REJECT_TIMEOUT] = "timeout",
		[ONLINE_MAG_REJECT_CANCELLED] = "cancelled",
		[ONLINE_MAG_REJECT_MATRIX] = "matrix",
		[ONLINE_MAG_REJECT_SAMPLE] = "sample",
		[ONLINE_MAG_REJECT_OVERFLOW] = "overflow",
		[ONLINE_MAG_REJECT_NO_BENEFIT] = "no-benefit",
	};
	printk("Online: enabled, %d training samples, dir_bias=%.2f\n", samples, (double)dir_bias);
	printk(
		"  Phase: %s; last result: %s; rejection: %s; fit_errno=%d\n",
		status.phase < ARRAY_SIZE(phases) ? phases[status.phase] : "unknown",
		status.outcome < ARRAY_SIZE(outcomes) ? outcomes[status.outcome] : "unknown",
		status.rejection < ARRAY_SIZE(rejections) ? rejections[status.rejection] : "unknown",
		status.fit_errno
	);
#if ZC_DIAGNOSTICS
	printk("  Last gate: %s\n", status.last_gate < ARRAY_SIZE(rejections) ? rejections[status.last_gate] : "unknown");
	if (status.score_valid) {
		printk(
			"  Evidence (%s, %u ms): radial samples=%u cells=%u; gravity samples=%u cells=%u; old_rms=%.4f "
			"new_rms=%.4f\n",
			status.score_phase < ARRAY_SIZE(phases) ? phases[status.score_phase] : "unknown",
			(unsigned)status.phase_age_ms,
			status.radial_count,
			status.radial_cells,
			status.dip_count,
			status.dip_cells,
			(double)status.old_rms,
			(double)status.new_rms
		);
		printk(
			"  Poles: radial=0x%02x gravity=0x%02x (all=0x3f); worst_cell_rms=%.4f max_error=%.4f\n",
			status.radial_poles,
			status.dip_poles,
			(double)status.worst_cell_rms,
			(double)status.max_radial_error
		);
		printk(
			"  Dip: old_sd=%.2f deg new_sd=%.2f deg window_delta=%.2f deg\n",
			(double)(status.old_dip_sd * 57.2957795f),
			(double)(status.new_dip_sd * 57.2957795f),
			(double)(status.dip_delta * 57.2957795f)
		);
	} else {
		printk(
			"  Evidence: no scored holdout; holdout_age=%u ms triggering_error=%.4f\n",
			(unsigned)status.phase_age_ms,
			(double)status.max_radial_error
		);
	}
#endif
}
#endif

static void print_sensor_summary(void)
{
	sensor_imu_calibration_t calibration;
	sensor_calibration_snapshot(&calibration);
	print_sensor_identity();
	print_odr_summary_line();

	printk(
		"Gyroscope bias: %.5f %.5f %.5f\n",
		(double)calibration.gyro_bias[0],
		(double)calibration.gyro_bias[1],
		(double)calibration.gyro_bias[2]
	);
#if CONFIG_SENSOR_USE_TCAL
	float current_gyro_offset[3];
	sensor_calibration_get_last_gyro_offset(current_gyro_offset);
	printk(
		"T-Cal: flag=%s apply=%s points=%u\n",
		sensor_tcal_get_enabled() ? "on" : "off",
		sensor_tcal_get_apply_mode_name(),
		retained->tempCalState.count
	);
	printk(
		"Gyroscope bias tcal (real-time): %.5f %.5f %.5f at %.2f C\n",
		(double)current_gyro_offset[0],
		(double)current_gyro_offset[1],
		(double)current_gyro_offset[2],
		(double)sensor_get_current_imu_temperature()
	);
#endif
	print_sens_calibration_info();
	printk("\nFusion: %s\n", sensor_get_sensor_fusion_name());
}

static void print_sensor_detail(void)
{
	sensor_imu_calibration_t calibration;
	sensor_calibration_snapshot(&calibration);
	printk("=== Sensor detail ===\n");
#if CONFIG_SENSOR_USE_MAGNETOMETER
	printk(
		"IMU: %s | Mag: %s (%s)\n",
		(retained->imu_addr & 0x7F) != 0x7F ? sensor_get_sensor_imu_name() : "Not searching",
		(retained->mag_addr & 0x7F) != 0x7F ? sensor_get_sensor_mag_name() : "Not searching",
		sensor_get_mag_enabled() ? "enabled" : "disabled"
	);
#else
	printk("IMU: %s | Mag: unavailable in this firmware\n",
		(retained->imu_addr & 0x7F) != 0x7F ? sensor_get_sensor_imu_name() : "Not searching");
#endif

	float mag_hz = sensor_get_mag_odr();
	float mag_feed_hz = sensor_get_mag_feed_hz();
	float work_time_ms = sensor_get_processing_work_time_ms();
	printk("\nRates:\n");
	printk("  Gyro ODR:    %.2f Hz\n", (double)sensor_get_gyro_odr());
	printk("  Accel ODR:   %.2f Hz\n", (double)sensor_get_accel_odr());
	if (mag_hz > 0.0f) {
		printk("  Mag ODR:     %.2f Hz\n", (double)mag_hz);
	} else {
		printk("  Mag ODR:     n/a\n");
	}
	if (mag_feed_hz > 0.0f) {
		printk("  Mag feed:    ~%.1f Hz\n", (double)mag_feed_hz);
	} else if (mag_hz > 0.0f && sensor_get_mag_enabled()) {
		printk("  Mag feed:    measuring...\n");
	}
	printk("  Fusion rate: %.2f Hz\n", (double)sensor_get_fusion_rate());
#if CONFIG_SENSOR_GYRO_OVERSAMPLING > 1 || CONFIG_SENSOR_ACCEL_OVERSAMPLING > 1
	printk(
		"  Oversample:  gyro %dx, accel %dx\n",
		CONFIG_SENSOR_GYRO_OVERSAMPLING,
		CONFIG_SENSOR_ACCEL_OVERSAMPLING
	);
#endif
	if (work_time_ms > 0.0f) {
		printk("  Work time:   ~%.1f ms/loop\n", (double)work_time_ms);
	} else {
		printk("  Work time:   n/a\n");
	}
	printk(
		"  Test mode:   %s (target=%u, effective=%u TPS)\n",
		test_mode_get() ? "enabled" : "disabled",
		test_mode_get_target_tps(),
		test_mode_effective_tps()
	);

#if CONFIG_SENSOR_USE_ACCEL_CALIBRATION
	printk("\nAccelerometer matrix:\n");
	for (int i = 0; i < 3; i++) {
		printk(
			"%.5f %.5f %.5f %.5f\n",
			(double)calibration.accel_matrix[0][i],
			(double)calibration.accel_matrix[1][i],
			(double)calibration.accel_matrix[2][i],
			(double)calibration.accel_matrix[3][i]
		);
	}

	printk("\nAccel calibration:\n");
	printk(
		"  Offset: [%.5f, %.5f, %.5f]\n",
		(double)calibration.accel_matrix[0][0],
		(double)calibration.accel_matrix[0][1],
		(double)calibration.accel_matrix[0][2]
	);
	float diag_x = calibration.accel_matrix[1][0];
	float diag_y = calibration.accel_matrix[2][1];
	float diag_z = calibration.accel_matrix[3][2];
	printk("  Scale: [%.5f, %.5f, %.5f]\n", (double)diag_x, (double)diag_y, (double)diag_z);
#endif
#if CONFIG_SENSOR_USE_MAGNETOMETER
	printk("Magnetometer matrix (stored):\n");
	for (int i = 0; i < 3; i++) {
		printk(
			"%.5f %.5f %.5f %.5f\n",
			(double)retained->magBAinv[0][i],
			(double)retained->magBAinv[1][i],
			(double)retained->magBAinv[2][i],
			(double)retained->magBAinv[3][i]
		);
	}
	print_mag_calibration_status();
#endif
}

static void print_connection(void)
{
	bool paired = retained->paired_addr[0];
	printk(paired ? "Tracker ID: %u\n" : "\nTracker ID: None\n", retained->paired_addr[1]);
	printk("Device address: %012llX\n", zc_device_address());
	uint64_t receiver_address;
	memcpy(&receiver_address, retained->paired_addr, sizeof(receiver_address));
	printk(
		paired ? "Receiver address: %012llX\n" : "Receiver address: None\n",
		(receiver_address >> 16) & 0xFFFFFFFFFFFF
	);

	// Display RF channel info (stored value is encoded)
	uint8_t rf_ch = esb_rf_channel_decode(retained->rf_channel);
	if (rf_ch != ESB_RF_CHANNEL_DEFAULT) {
		printk("RF Channel: %u (custom)\n", rf_ch);
	} else {
		printk("RF Channel: %u (default)\n", CONFIG_RADIO_RF_CHANNEL);
	}
#ifdef ZC_BOARD_BL702S
	zc_power_report();
#endif
}

static void print_battery(void)
{
	int battery_mV = sys_get_valid_battery_mV();
	int16_t calibrated_pptt = sys_get_calibrated_battery_pptt(sys_get_valid_battery_pptt());
	uint64_t unplugged_time = sys_get_last_unplugged_time();
	uint64_t remaining = sys_get_battery_remaining_time_estimate();
	uint64_t runtime = sys_get_battery_runtime_estimate();
	if (battery_mV > 0 && calibrated_pptt >= 0) {
		struct zc_duration age = zc_duration_from_ticks(k_uptime_ticks() - unplugged_time);
		if (age.hours || age.minutes) {
			printk("Battery: %.0f%% (Read %uh %umin ago)\n", (double)calibrated_pptt / 100.0,
			       age.hours, age.minutes);
		} else {
			printk("Battery: %.0f%%\n", (double)calibrated_pptt / 100.0);
		}
	} else if (battery_mV > 0) {
		printk("Battery: %d mV (charge level not available)\n", battery_mV);
	} else {
		printk("Battery: Waiting for valid unplugged reading\n");
	}
	if (remaining > 0) {
		struct zc_duration duration = zc_duration_from_ticks(remaining);
		printk("Remaining runtime: %uh %umin\n", duration.hours, duration.minutes);
	} else {
		printk("Remaining runtime: Not available\n");
	}
	if (runtime > 0) {
		struct zc_duration duration = zc_duration_from_ticks(runtime);
		printk("Fully charged runtime: %uh %umin\n", duration.hours, duration.minutes);
	} else {
		printk("Fully charged runtime: Not available\n");
	}
}

static void print_info(void)
{
	print_board();
#if CONFIG_CUSTOMER_INFO
	printk("\n");
	customer_info_report(CUSTOMER_INFO_REPORT_CONSOLE_SUMMARY);
#endif
	printk("\n");
	print_sensor_summary();
	printk("\n");
	print_connection();
	printk("\n");
	print_battery();
}

static void print_uptime(const uint64_t ticks, const char *name)
{
	struct zc_duration t = zc_duration_from_ticks(ticks);
	printk("%s: %02u:%02u:%02u.%03u,%03u\n", name, t.hours, t.minutes, t.seconds,
	       t.micros / 1000u, t.micros % 1000u);
}

static void print_battery_tracker(void)
{
	int adc_mV = sys_get_battery_mV();
	printk("ADC: %d mV\n", adc_mV);

	int battery_mV = sys_get_valid_battery_mV();
	int16_t pptt = sys_get_valid_battery_pptt();
	int16_t calibrated_pptt = sys_get_calibrated_battery_pptt(pptt);
	uint64_t unplugged_time = sys_get_last_unplugged_time();
	if (battery_mV > 0 && calibrated_pptt >= 0) {
		printk(
			"\nBattery: %.2f%% (Raw %.2f%%, %d mV)\n",
			(double)calibrated_pptt / 100.0,
			(double)pptt / 100.0,
			battery_mV
		);
	} else if (battery_mV > 0) {
		printk("\nBattery: %d mV (charge level not available)\n", battery_mV);
	} else {
		printk("\nBattery: Waiting for valid unplugged reading\n");
	}
	if (unplugged_time > 0) {
		print_uptime(k_uptime_ticks() - unplugged_time, "Last updated");
	} else {
		printk("Last updated: Never\n");
	}

	uint64_t runtime = sys_get_battery_runtime_estimate();
	uint64_t runtime_min = sys_get_battery_runtime_min_estimate();
	uint64_t runtime_max = sys_get_battery_runtime_max_estimate();
	uint64_t remaining = sys_get_battery_remaining_time_estimate();
	if (remaining > 0) {
		print_uptime(remaining, "\nRemaining runtime");
	} else {
		printk("Remaining runtime: Not available\n");
	}
	if (runtime > 0) {
		print_uptime(runtime, "Fully charged runtime");
	} else {
		printk("Fully charged runtime: Not available\n");
	}
	if (runtime_min > 0) {
		print_uptime(runtime_min, "Minimum runtime");
	} else {
		printk("Minimum runtime: Not available\n");
	}
	if (runtime_max > 0) {
		print_uptime(runtime_max, "Maximum runtime");
	} else {
		printk("Maximum runtime: Not available\n");
	}

	int16_t last_min = sys_get_last_cycle_min_pptt();
	int16_t last_max = sys_get_last_cycle_max_pptt();
	int16_t last_calibrated_min = sys_get_calibrated_battery_pptt(last_min);
	int16_t last_calibrated_max = sys_get_calibrated_battery_pptt(last_max);
	uint64_t last_runtime = sys_get_last_cycle_runtime();
	if (last_min >= 0 && last_max >= 0 && last_runtime > 0) {
		printk(
			"\nLast discharge cycle: %.2f%% -> %.2f%% (Raw %.2f%% -> %.2f%%)\n",
			(double)last_calibrated_max / 100.0,
			(double)last_calibrated_min / 100.0,
			(double)last_max / 100.0,
			(double)last_min / 100.0
		);
		print_uptime(last_runtime, "Last cycle runtime");
	} else {
		printk("\nLast cycle: Not available\n");
	}

	uint8_t coverage = sys_get_battery_calibration_coverage() * 5;
	int16_t min = sys_get_calibrated_battery_range_min_pptt();
	int16_t max = sys_get_calibrated_battery_range_max_pptt();
	if (min >= 0 && max >= 0) {
		printk(
			"\nCalibration: %.0f%% - %.0f%% (%.0f%% coverage)\n",
			(double)min / 100.0,
			(double)max / 100.0,
			(double)coverage
		);
	} else {
		printk("\nCalibration: None\n");
	}
	printk("Cycle count: ~%.2f\n", (double)sys_get_battery_cycles() / 20.0);

	// Print debug information
	sys_print_battery_tracker_debug();
}

static void print_meow(void)
{
	const uint32_t combinations = ARRAY_SIZE(meows) * ARRAY_SIZE(meow_punctuations) * ARRAY_SIZE(meow_suffixes);
	uint32_t ticks = (uint64_t)k_uptime_ticks() % combinations;
	uint8_t meow = ticks / (ARRAY_SIZE(meow_punctuations) * ARRAY_SIZE(meow_suffixes));
	ticks %= (ARRAY_SIZE(meow_punctuations) * ARRAY_SIZE(meow_suffixes));
	uint8_t punctuation = ticks / ARRAY_SIZE(meow_suffixes);
	uint8_t suffix = ticks % ARRAY_SIZE(meow_suffixes);

	printk("%s%s%s\n", meows[meow], meow_punctuations[punctuation], meow_suffixes[suffix]);
}

static void print_button_help(void)
{
	printk("Button Functions (current build):\n");
#if CONSOLE_BUTTON_EXISTS
#ifdef CONFIG_BL702
	/* BL702-PORT: a single click is ignored (system.c), it does not reboot. */
	printk("  Short press (1x):          Nothing\n");
#else
	printk("  Short press (1x):          Reboot (blocked in test mode)\n");
#endif
#if CONFIG_USER_EXTRA_ACTIONS
	printk("  Quick press (2x):          Calibrate sensor ZRO\n");
	printk("  Quick press (3x):          Reset active pairing\n");
#if DFU_EXISTS
#if defined(CONFIG_BOARD_STYRIA_MINI_UF2)
	printk("  Quick press (6x/7x):       Enter DFU bootloader\n");
#else
	printk("  Quick press (4x/5x):       Enter DFU bootloader\n");
#endif
#if ADAFRUIT_BOOTLOADER
	printk("  Quick press (8x/9x):       Enter OTA DFU (BLE) if flashed SD (softdevice) firmware\n");
#else
	printk("  Quick press (8x/9x):       Enter DFU bootloader\n");
#endif
#endif
#if USER_SHUTDOWN_ENABLED
	printk("  Hold (~1s):                Power off; keep holding ~5s to cancel\n");
#else
	printk("  Hold (~1s):                Reboot; keep holding ~5s to cancel\n");
#endif
#else
#if USER_SHUTDOWN_ENABLED
	printk("  Hold (~1s):                Power off; keep holding ~5s to reset pairing\n");
#else
	printk("  Hold (~1s):                Reboot; keep holding ~5s to reset pairing\n");
#endif
#endif
#if USB_EXISTS && DFU_EXISTS
	printk("  Hold while USB connects:   Enter DFU bootloader\n");
#endif
	printk("  During OTA:                Button actions are blocked\n");
#else
	printk("  No sw0 button is defined for this board\n");
#endif
#if CONFIG_SENSOR_TCAL_HEATED && DT_NODE_HAS_PROP(DT_ALIAS(heater_button), gpios)
	printk("  Heater button hold (3s):   Start heated T-Cal at %d C (release first)\n",
	       CONFIG_SENSOR_TCAL_HEATED_DEFAULT_TARGET_C);
	printk("                            Ignored during OTA or an active heated session\n");
#endif
	printk("\n");
}

static void print_help(void)
{
#if !ZC_DIAGNOSTICS
	printk("info | sensor | uptime | battery | ping [stats] | meow\n"
	       "scan | calibrate [acc] | 6-side | sens <x>,<y>,<z> | sens auto <x|y|z> [rev] | sens reset\n");
	printk(
#if CONFIG_SENSOR_USE_MAGNETOMETER
	       "mag <on|off|cal|clear|auto on|auto off>\n"
#endif
	       "set <address> | pair | clear | channel <n> | clearchannel | wom enter | wom timeout [minutes]\n"
	       "tdma [on|off] | test [on|off] | shutdown | reboot\n");
	printk("reset <zro|acc|sens|bat|fusion|all"
#if CONFIG_SENSOR_USE_MAGNETOMETER
	       "|mag"
#endif
	       ">\n");
#else
	printk("\n=== Available Commands ===\n\n");
	printk("Device Information:\n");
	printk("  info                       Get device information\n");
#if CONFIG_CUSTOMER_INFO
	printk("  customer                   Get manufacturing provenance details\n");
#endif
	printk("  sensor                     Get sensor rates and calibration\n");
	printk("  uptime                     Get device uptime\n");
	printk("  battery                    Get battery information\n");
	printk("\n");
	printk("Sensor Management:\n");
	printk("  scan                       Restart sensor scan\n");
	printk("  calibrate                  Calibrate sensor ZRO\n");
#if CONFIG_SENSOR_USE_ACCEL_CALIBRATION
	printk("  calibrate acc              Calibrate accelerometer (18 orientations)\n");
	printk("  6-side                     Alias for calibrate acc\n");
#endif
#if CONFIG_SENSOR_USE_MAGNETOMETER
	printk("  mag                        Show magnetometer status\n");
	printk("  mag on|off                 Enable/disable magnetometer\n");
	printk("  mag auto on|off     Enable/disable online magnetometer calibration\n");
	printk("  mag debug on|off           Toggle online calibration logs (runtime only)\n");
	printk("  mag clear                  Clear magnetometer calibration\n");
	printk("  mag cal                    Start magnetometer calibration\n");
#endif
#if CONFIG_SENSOR_USE_SENS_CALIBRATION
	printk("  sens <x>,<y>,<z>           Set gyro sensitivity (deg diff over %u rev)\n", (int)CONFIG_SENSOR_SENS_REV);
	printk("  sens auto <x|y|z> [rev]    Auto-calibrate gyro sensitivity by spinning (default %u rev)\n", SENS_CAL_DEFAULT_REVOLUTIONS);
	printk("  sens reset                 Reset gyro sensitivity calibration\n");
#endif
#if CONFIG_SENSOR_USE_TCAL
	// Update the help string to show the new command set
	printk("  tcal <on|off|status|dump|test temp|remove index|auto on|auto off> Temperature calibration\n");
	printk("  tcal export                         One-line lossless temperature backup\n");
	printk("  tcal import                         Wait for ready, paste backup; Ctrl-C cancels\n");
#if CONFIG_SENSOR_TCAL_HEATED
	printk("  tcal heat <start [temp]|stop|status> Closed-loop heated calibration\n");
#endif
#endif
	printk("\n");
	printk("Connection:\n");
	printk("  set <address>              Manually set receiver\n");
	printk("  pair                       Enter pairing mode\n");
	printk("  clear                      Clear pairing data\n");
	printk("  tdma <on|off>              Enable/disable TDMA scheduling\n");
#if ZC_DIAGNOSTICS
	printk("  radio <on|off>             Stop/restart ESB radio (diagnostic A/B for IMU noise)\n");
#endif
	printk("\n");
	printk("  channel <0-100>            Set RF channel (saved to NVS)\n");
	printk("    Example: channel 25       Set RF channel to 25\n");
	printk("  clearchannel               Clear RF channel (use default)\n");
	printk("\n");
	printk("System:\n");
	printk("  wom timeout [minutes]      Query/set normal WOM timeout (1-35791 min; 0=default)\n");
	printk("                             Low-activity wake timeout stays unchanged\n");
	printk("  wom enter                  Request wake-on-motion sleep after >=5 s warning\n");
	printk("  shutdown                   Power off the device\n");
	printk("  reboot                     Soft reset the device\n");
#if DFU_EXISTS
	printk("  dfu                        Enter DFU bootloader\n");
#if ADAFRUIT_BOOTLOADER
	printk("  dfu ota                    Enter OTA DFU (BLE)\n");
#endif
#endif
	printk("\n");
	printk("Other:\n");
	printk("  ping                       Flash LED (same as remote PING command)\n");
	printk("  meow                       Meow!\n");
#if ZC_DIAGNOSTICS
	printk("  nvs                        Show NVS usage statistics\n");
#if CONFIG_THREAD_ANALYZER
	printk("  stack                      Print thread and ISR stack high-water usage\n");
#endif
#endif
	printk("  help                       Show this help message\n");
#if ZC_DIAGNOSTICS
	printk(
		"  debug [duration]           Start sensor debug mode at FIFO rate (1-%us, default 1s)\n",
		SENSOR_DEBUG_MAX_DURATION_SEC
	);
#if CONFIG_VQF_BENCH
	printk("  vqfbench [iterations]      Benchmark VQF update paths (default 1000)\n");
#endif
#endif
	printk("\n");
	printk("Reset Commands:\n");
	printk("  reset zro                  Reset ZRO calibration\n");
#if CONFIG_SENSOR_USE_ACCEL_CALIBRATION
	printk("  reset acc                  Reset accelerometer calibration\n");
#endif
#if CONFIG_SENSOR_USE_SENS_CALIBRATION
	printk("  reset sens                 Reset gyro sensitivity calibration\n");
#endif
#if CONFIG_SENSOR_USE_TCAL
	printk("  reset tcal                 Reset temperature calibration\n");
#endif
#if CONFIG_SENSOR_USE_MAGNETOMETER
	printk("  reset mag                  Reset magnetometer calibration\n");
#endif
	printk("  reset bat                  Reset battery tracker\n");
	printk("  reset all                  Clear all settings\n");
	printk("\n");
	print_button_help();
#endif
}

// --- Command Implementations ---

static bool console_feedback_enabled;

/* Parser failures terminate only the attempted request, never an owner's
 * already-running operation. Applied/accepted outcomes belong to that owner. */
static void console_reject(void)
{
	if (!console_feedback_enabled) {
		return;
	}
	led_request_event(LED_OWNER_SYSTEM, led_request_id(), led_event_id(), LED_REJECTED);
}

static bool console_require_args(size_t argc, size_t minimum, size_t maximum, const char *usage)
{
	if (argc >= minimum && argc <= maximum) {
		return true;
	}
	printk("%s", usage ? usage : "Invalid number of arguments\n");
	console_reject();
	return false;
}

#if CONFIG_SENSOR_USE_SENS_CALIBRATION
static void cmd_sens_set(float x, float y, float z)
{
	const float degrees[3] = {x, y, z};
	int err = sensor_calibration_set_sensitivity(degrees);
	if (err) {
		printk("Error: Sensitivity update failed: %d (RAM may already be updated).\n", err);
	} else {
		printk("Gyro sensitivity difference set to: %.3f, %.3f, %.3f\n",
			(double)x, (double)y, (double)z);
	}
}

static void cmd_sens_reset(void)
{
	int err = sensor_calibration_reset_sensitivity();
	if (err) {
		printk("Error: Sensitivity reset failed: %d (RAM may already be updated).\n", err);
	} else {
		printk("Gyro sensitivity reset.\n");
	}
}

static void cmd_sens_auto(const char *axis_str, const char *rev_str)
{
	// Axis is a single character; the command parser has already lowercased it.
	if (axis_str == NULL || axis_str[0] == '\0' || axis_str[1] != '\0') {
		printk("Error: Specify a single axis. Use: 'sens auto <x|y|z> [revolutions]'.\n");
		console_reject();
		return;
	}

	uint8_t axis;
	switch (axis_str[0]) {
	case 'x':
		axis = 0;
		break;
	case 'y':
		axis = 1;
		break;
	case 'z':
		axis = 2;
		break;
	default:
		printk("Error: Invalid axis '%s'. Use x, y, or z.\n", axis_str);
		console_reject();
		return;
	}

	uint16_t revolutions = SENS_CAL_DEFAULT_REVOLUTIONS;
	if (rev_str != NULL) {
		long value;
		if (!parse_long_bounded(rev_str, 1, SENS_CAL_MAX_REVOLUTIONS, &value)) {
			printk("Error: Invalid revolutions '%s'. Use 1 to %u.\n", rev_str, SENS_CAL_MAX_REVOLUTIONS);
			console_reject();
			return;
		}
		revolutions = (uint16_t)value;
	}

	int err = sensor_request_calibration_sens(axis, revolutions);
	if (err) {
		printk("Error: Calibration request rejected: %d.\n", err);
		return;
	}
	char axis_char = "XYZ"[axis];
	printk("Gyro sensitivity auto-calibration started on %c axis (%u rev).\n", axis_char, revolutions);
	printk("  1. Hold the tracker still while the LED is steady.\n");
	printk("  2. When it pulses, spin %u full turns about the %c axis, then stop.\n", revolutions, axis_char);
}
#endif

static void cmd_reset_zro(void)
{
	int err = sensor_calibration_reset_imu();
	if (err) {
		printk("Error: IMU calibration reset rejected: %d.\n", err);
	}
}

#if CONFIG_SENSOR_USE_ACCEL_CALIBRATION
static void cmd_reset_acc(void)
{
	int err = sensor_calibration_reset_accel();
	if (err) {
		printk("Error: Accelerometer calibration reset rejected: %d.\n", err);
	}
}
#endif

#if CONFIG_SENSOR_USE_TCAL
static void cmd_reset_tcal(void)
{
	sensor_tcal_clear();
}
#endif

static void cmd_reset_bat(void)
{
	sys_reset_battery_tracker();
}

static void cmd_fusion_reset(void)
{
	printk("Resetting fusion (invalidating quaternion).\n");
	int err = sensor_request_fusion_reset(true);
	if (err) {
		printk("Fusion reset rejected: %d.\n", err);
	} else {
		printk("Fusion reset requested.\n");
	}
}

static void cmd_ping_start(void)
{
	printk("Ping received! Flashing LED.\n");
	led_identify();
}

static void cmd_shutdown(void)
{
	int err = sys_command_shutdown();
	if (err < 0) {
		printk("Shutdown request rejected: %d\n", err);
	} else {
		printk("Shutdown request accepted.\n");
	}
}

static inline void strtolower(char *str)
{
	for (int i = 0; str[i] != '\0'; i++) {
		str[i] = (char)tolower((unsigned char)str[i]);
	}
}

typedef void (*console_cmd_fn)(size_t argc, char **argv);
enum console_feedback_class { CONSOLE_QUERY, CONSOLE_MUTATION, CONSOLE_MIXED };

struct console_cmd {
	const char *name;
	console_cmd_fn fn;
	enum console_feedback_class feedback;
	uint8_t argc_min;
	uint8_t argc_max;
	const char *usage;
};

static void console_cmd_help(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	print_help();
}

static void console_cmd_info(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	print_info();
}

#if CONFIG_CUSTOMER_INFO
static void console_cmd_customer(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	customer_info_report(CUSTOMER_INFO_REPORT_CONSOLE_DETAILS);
}
#endif

static void console_cmd_sensor(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
#if ZC_DIAGNOSTICS
	print_sensor_detail();
#else
	print_sensor_summary();
#endif
}

static void console_cmd_uptime(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	uint64_t uptime = k_uptime_ticks();
	print_uptime(uptime, "Uptime");
	print_uptime(uptime - retained->uptime_latest + retained->uptime_sum, "Accumulated");
}

static void console_cmd_shutdown(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	cmd_shutdown();
}

static void console_cmd_reboot(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	int err = sys_user_reboot();
	if (err) {
		printk("Error: Reboot request rejected: %d.\n", err);
	}
}

static void console_cmd_battery(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
#if ZC_DIAGNOSTICS
	print_battery_tracker();
#else
	print_battery();
#endif
}

static void console_cmd_scan(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	int err = sensor_request_scan(true, true);
	if (err) {
		printk("Error: Sensor scan failed: %d.\n", err);
	}
}

static void console_calibrate_acc(void)
{
#if CONFIG_SENSOR_USE_ACCEL_CALIBRATION
	sensor_request_calibration_accel();
#else
	printk("Accelerometer calibration is disabled in this firmware.\n");
	console_reject();
#endif
}

static void console_cmd_calibrate(size_t argc, char **argv)
{
	if (argc == 1) {
		sensor_request_calibration();
	} else if (argc == 2 && strcmp(argv[1], "acc") == 0) {
		console_calibrate_acc();
	} else {
		printk("Usage: calibrate [acc]\n");
		console_reject();
	}
}

#if CONFIG_SENSOR_USE_SENS_CALIBRATION
static void console_cmd_sens(size_t argc, char **argv)
{
	char *arg = argv[1];
	char *arg2 = argc > 2 ? argv[2] : NULL;
	char *arg3 = argc > 3 ? argv[3] : NULL;

	// check if this is the auto-calibration subcommand
	if (strcmp(arg, "auto") == 0) {
		if (argc > 4) {
			printk("Error: Too many arguments. Use: 'sens auto <x|y|z> [revolutions]'.\n");
			console_reject();
		} else {
			cmd_sens_auto(arg2, arg3);
		}
	}
	// check if the argument is "reset"
	else if (strcmp(arg, "reset") == 0) {
		if (console_require_args(argc, 2, 2, NULL)) {
			cmd_sens_reset();
		}
	} else {
		if (!console_require_args(argc, 2, 2, NULL)) {
			return;
		}
		float values[3];
		if (parse_float_triplet(arg, values)) {
			cmd_sens_set(values[0], values[1], values[2]);
		} else {
			printk("Error: Invalid format. Use: 'sens <x>,<y>,<z>', 'sens auto <x|y|z> [rev]', or 'sens reset'.\n");
			printk("Example: sens 10.5,-2.1,15.0\n");
			console_reject();
		}
	}
}
#endif

#if CONFIG_SENSOR_USE_TCAL
#if CONFIG_SENSOR_TCAL_HEATED
static void console_cmd_tcal_heat(size_t argc, char **argv)
{
	if (argc < 3 || argc > 4) {
		printk("Error: Use: tcal heat <start [temp]|stop|status>\n");
		console_reject();
		return;
	}
	int err;
	if (strcmp(argv[2], "start") == 0) {
		float target = CONFIG_SENSOR_TCAL_HEATED_DEFAULT_TARGET_C;
		if (argc == 4) {
			char *end = NULL;
			errno = 0;
			target = strtof(argv[3], &end);
			if (end == argv[3] || *end != '\0' || errno == ERANGE || !v_finite(&target, 1)) {
				printk("Error: Heated T-Cal target must be a finite temperature in C\n");
				console_reject();
				return;
			}
		}
		err = sensor_tcal_heated_start(target);
	} else if (strcmp(argv[2], "stop") == 0 && argc == 3) {
		err = sensor_tcal_heated_stop();
	} else if (strcmp(argv[2], "status") == 0 && argc == 3) {
		sensor_tcal_heated_report();
		return;
	} else {
		printk("Error: Use: tcal heat <start [temp]|stop|status>\n");
		console_reject();
		return;
	}
	if (err) {
		const char *reason;
		switch (err) {
		case -EBUSY: reason = "calibration or maintenance already owns the sensor"; break;
		case -EAGAIN: reason = "sensor or fresh temperature not ready"; break;
		case -ENOTSUP: reason = "required sensor or heater capability unavailable"; break;
		case -ESHUTDOWN: reason = "sensor or power lifecycle admission closed"; break;
		case -ENODEV: reason = "heater or external power unavailable"; break;
		case -ENODATA: reason = "required sensor observations unavailable"; break;
		case -EINVAL:
		case -ERANGE: reason = "target temperature outside permitted range"; break;
		case -EALREADY: reason = "session already completed or inactive"; break;
		default: reason = "heater/session operation failed; inspect status"; break;
		}
		printk("Error: Heated T-Cal %s: %s (%d)\n", argv[2], reason, err);
	}
	/* A successful reservation is not a completed calibration or NVS save. */
	sensor_tcal_heated_report();
}
#endif

static void console_cmd_tcal(size_t argc, char **argv)
{
	if (strcmp(argv[1], "export") == 0 || strcmp(argv[1], "import") == 0) {
		sensor_tcal_backup_command(argc, argv, console_command_input_generation);
		return;
	}
#if CONFIG_SENSOR_TCAL_HEATED
	if (strcmp(argv[1], "heat") == 0) {
		console_cmd_tcal_heat(argc, argv);
		return;
	}
#endif
	char *subcmd = argv[1];
	char *arg2 = argc > 2 ? argv[2] : NULL;
	size_t minimum = (strcmp(subcmd, "auto") == 0 || strcmp(subcmd, "remove") == 0) ? 3 : 2;
	size_t maximum = (strcmp(subcmd, "auto") == 0 || strcmp(subcmd, "remove") == 0 ||
		strcmp(subcmd, "test") == 0 || strcmp(subcmd, "boot") == 0) ? 3 : 2;
	if (!console_require_args(argc, minimum, maximum, NULL)) {
		return;
	}

	if (strcmp(subcmd, "on") == 0) {
		sensor_tcal_set_enabled(true);
		if (sensor_tcal_get_enabled()) {
			printk("T-Cal compensation enabled\n");
		}
	} else if (strcmp(subcmd, "off") == 0) {
		sensor_tcal_set_enabled(false);
		if (!sensor_tcal_get_enabled()) {
			printk("T-Cal compensation disabled (using static gyro bias)\n");
		}
	} else if (strcmp(subcmd, "status") == 0) {
		sensor_tcal_status();
		printk(
			"T-Cal compensation: %s | apply=%s\n",
			sensor_tcal_get_enabled() ? "enabled" : "disabled",
			sensor_tcal_get_apply_mode_name()
		);
		printk("Auto-calibration: %s\n", sensor_tcal_get_auto_calibration() ? "enabled" : "disabled");
	} else if (strcmp(subcmd, "clear") == 0) {
		cmd_reset_tcal();
	} else if (strcmp(subcmd, "auto") == 0) {
		char *auto_arg = arg2;
		if (strcmp(auto_arg, "on") == 0) {
			sensor_tcal_set_auto_calibration(true);
			if (sensor_tcal_get_auto_calibration()) {
				printk("T-Cal auto-calibration enabled. Device will auto-calibrate when resting.\n");
				printk("Note: Sleep timeout will be prevented during auto-calibration mode.\n");
			}
		} else if (strcmp(auto_arg, "off") == 0) {
			sensor_tcal_set_auto_calibration(false);
			if (!sensor_tcal_get_auto_calibration()) {
				printk("T-Cal auto-calibration disabled.\n");
			}
		} else {
			printk("Error: Invalid argument '%s'. Use: tcal auto <on|off>\n", auto_arg);
			console_reject();
		}
	} else if (strcmp(subcmd, "dump") == 0) {
		if (retained->tempCalState.count == 0) {
			printk("No temperature calibration points have been collected.\n");
			return;
		}

		printk("Dumping %u collected temperature calibration points:\n", retained->tempCalState.count);
		printk("--------------------------------------------------\n");
		printk("Index | Temp (C) | Bias X   | Bias Y   | Bias Z   |\n");
		printk("--------------------------------------------------\n");

		uint16_t points_printed = 0;
		for (int i = 0; i < TCAL_BUFFER_SIZE; i++) {
			if (retained->tempCalPoints[i].temp != 0.0f) {
				printk(
					" %-4d | %-8.2f | %-8.5f | %-8.5f | %-8.5f\n",
					i,
					(double)retained->tempCalPoints[i].temp,
					(double)retained->tempCalPoints[i].bias[0],
					(double)retained->tempCalPoints[i].bias[1],
					(double)retained->tempCalPoints[i].bias[2]
				);
				points_printed++;
			}

			if (points_printed % 10 == 0 && points_printed > 0) {
				k_msleep(20);
			}
		}
		printk("--------------------------------------------------\n");
		printk("End of dump. Total points printed: %u\n", points_printed);
	} else if (strcmp(subcmd, "remove") == 0) {
		char *idx_str = arg2;
		char *endptr = NULL;
		errno = 0;
		long index = strtol(idx_str, &endptr, 10);

		if (endptr == NULL || endptr == idx_str || errno == ERANGE || index < INT_MIN || index > INT_MAX) {
			printk("Error: Invalid index '%s'. Please provide a number.\n", idx_str);
			console_reject();
		} else {
			while (*endptr != '\0' && isspace((unsigned char)*endptr)) {
				endptr++;
			}

			if (*endptr != '\0') {
				printk("Error: Invalid characters after index '%s'.\n", idx_str);
				console_reject();
			} else {
				sensor_tcal_remove_point((int)index);
			}
		}
	} else if (strcmp(subcmd, "test") == 0) {
		char *temp_str = arg2;
		if (temp_str == NULL) {
			float current_temp = sensor_get_current_imu_temperature();
			if (!isfinite(current_temp)) {
				printk("Error: Cannot read current temperature. Please specify temperature: tcal test <temp>\n");
			} else {
				sensor_tcal_test_methods(current_temp);
			}
		} else {
			char *endptr = NULL;
			errno = 0;
			float test_temp = strtof(temp_str, &endptr);

			if (endptr == temp_str || *endptr != '\0' || errno == ERANGE || !isfinite(test_temp)) {
				printk("Error: Invalid temperature '%s'. Use: tcal test <temp>\n", temp_str);
				printk("Example: tcal test 25.5\n");
			} else {
				sensor_tcal_test_methods(test_temp);
			}
		}
	} else if (strcmp(subcmd, "check") == 0) {
		float current_temp = sensor_get_current_imu_temperature();
		if (isnan(current_temp)) {
			printk("Error: Cannot read current temperature.\n");
		} else {
			float closest_temp, distance_c;
			bool needs_cal = sensor_tcal_needs_nearby_point(current_temp, &closest_temp, &distance_c);
			printk("Current temperature: %.2fC\n", (double)current_temp);
			if (!isnan(closest_temp)) {
				printk("Closest calibration point: %.2fC (distance: %.2fC)\n",
					(double)closest_temp, (double)distance_c);
				float sampling_interval = 1.0f / CONFIG_SENSOR_POLY_STEPS_PER_DEGREE;
				printk("Configured sampling interval: %.2fC\n", (double)sampling_interval);
				if (needs_cal) {
					printk("Status: NEEDS calibration (distance > interval, auto-cal may trigger)\n");
				} else {
					printk("Status: Calibration sufficient (within sampling interval)\n");
				}
			} else {
				printk("Status: No calibration data available (auto-cal will trigger)\n");
			}
		}
	} else if (strcmp(subcmd, "boot") == 0) {
		char *boot_arg = arg2;
		if (boot_arg == NULL) {
			printk("Boot Calibration Status:\n");
			printk("  Enabled: %s\n", retained->bootCalState.enabled ? "yes" : "no");
			printk("  Completed: %s\n", retained->bootCalState.completed ? "yes" : "no");
			printk("  Attempts: %u\n", retained->bootCalState.attempt_count);
			printk("  D_offset valid: %s\n", retained->bootCalState.doffset_valid ? "yes" : "no");
			if (retained->bootCalState.doffset_valid) {
				printk("  D_offset: [%.5f, %.5f, %.5f] dps\n",
					(double)retained->bootCalState.doffset[0],
					(double)retained->bootCalState.doffset[1],
					(double)retained->bootCalState.doffset[2]);
			}
			printk("\nUsage: tcal boot <on|off>\n");
		} else if (strcmp(boot_arg, "on") == 0) {
			sensor_boot_cal_set_enabled(true);
			printk("Boot calibration enabled. Will calibrate on next boot.\n");
		} else if (strcmp(boot_arg, "off") == 0) {
			sensor_boot_cal_set_enabled(false);
			printk("Boot calibration disabled.\n");
		} else {
			printk("Error: Invalid argument '%s'. Use: tcal boot <on|off>\n", boot_arg);
			console_reject();
		}
	} else {
		printk("Error: Invalid argument '%s'. Use: <status|clear|dump|test temp|remove index|check|auto on|auto off|boot on|boot off>\n", subcmd);
		console_reject();
	}
}
#endif

static void console_cmd_calibrate_acc_alias(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	printk("'6-side' is an alias; try 'calibrate acc' next time.\n");
	console_calibrate_acc();
}

#if CONFIG_SENSOR_USE_MAGNETOMETER
static void console_cmd_mag(size_t argc, char **argv)
{
	char *arg = argc > 1 ? argv[1] : NULL;
	char *arg2 = argc > 2 ? argv[2] : NULL;
	if (arg != NULL) {
		size_t expected = (strcmp(arg, "auto") == 0 || strcmp(arg, "online") == 0 ||
			(ZC_DIAGNOSTICS && strcmp(arg, "debug") == 0)) ? 3 : 2;
		if (!console_require_args(argc, expected, expected, NULL)) {
			return;
		}
	}

	if (arg == NULL) {
		// No argument: show status
		printk("Magnetometer: %s\n", sensor_get_mag_enabled() ? "enabled" : "disabled");
		printk("Hardware: %s\n", sensor_get_sensor_mag_name());
		printk("Magnetometer matrix (stored):\n");
		for (int i = 0; i < 3; i++) {
			printk(
				"%.5f %.5f %.5f %.5f\n",
				(double)retained->magBAinv[0][i],
				(double)retained->magBAinv[1][i],
				(double)retained->magBAinv[2][i],
				(double)retained->magBAinv[3][i]
			);
		}
		print_mag_calibration_status();
	} else {
		char *subcmd = arg;
		if (strcmp(subcmd, "on") == 0) {
			printk("Enabling magnetometer\n");
			sensor_set_mag_enabled(true);
		} else if (strcmp(subcmd, "off") == 0) {
			printk("Disabling magnetometer\n");
			sensor_set_mag_enabled(false);
		} else if (strcmp(subcmd, "auto") == 0 || strcmp(subcmd, "online") == 0) {
			char *state = arg2;

			if (strcmp(state, "on") == 0) {
				sensor_calibration_set_online_mag_enabled(true);
				printk("Online magnetometer calibration enabled\n");
			} else if (strcmp(state, "off") == 0) {
				sensor_calibration_set_online_mag_enabled(false);
				printk("Online magnetometer calibration disabled\n");
			} else {
				printk("Usage: mag %s <on|off>\n", subcmd);
				console_reject();
			}
#if ZC_DIAGNOSTICS
		} else if (strcmp(subcmd, "debug") == 0) {
			if (strcmp(arg2, "on") != 0 && strcmp(arg2, "off") != 0) {
				printk("Usage: mag debug <on|off>\n");
				console_reject();
			} else {
				sensor_calibration_set_online_mag_debug(strcmp(arg2, "on") == 0);
				printk(
					"Online mag debug: %s (runtime only)\n",
					sensor_calibration_get_online_mag_debug() ? "on" : "off"
				);
			}
#endif
		} else if (strcmp(subcmd, "clear") == 0) {
			int err = sensor_calibration_clear_mag(NULL, true, true);
			if (err) {
				printk("Error: Magnetometer calibration clear rejected (%d)\n", err);
			} else {
				printk("Magnetometer calibration cleared\n");
			}
		} else if (strcmp(subcmd, "cal") == 0 || strcmp(subcmd, "calibrate") == 0) {
			int err = sensor_request_calibration_mag();
			if (err) {
				printk("Error: Magnetometer calibration request rejected (%d)\n", err);
			} else {
				printk("Magnetometer calibration requested\n");
			}
		} else {
			printk("Usage: mag [on|off|clear|cal|auto <on|off>]\n");
			console_reject();
		}
	}
}
#endif

static void console_cmd_set(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	char *arg = argv[1];
	uint64_t addr = parse_u64(arg, 16);
	char buf[17];
	snprintk(buf, 17, "%016llx", addr);
	if (addr != 0 && strcmp(buf, arg) == 0) {
		esb_set_pair(addr);
	} else {
		printk("Invalid address\n");
		console_reject();
	}
}

static void console_cmd_pair(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	esb_user_pair();
}

static void console_cmd_clear(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	esb_clear_pair();
}

static void console_cmd_wom(size_t argc, char **argv)
{
	if (strcmp(argv[1], "enter") == 0) {
		if (!console_require_args(argc, 2, 2, NULL)) {
			return;
		}
		int err = sys_request_WOM_now();
		if (err) {
			printk("WOM entry rejected: %d.\n", err);
			console_reject();
		} else {
			printk("WOM entry accepted; at least 5 s warning before sleep "
			       "(pending repeats keep the original deadline; safety checks still apply).\n");
		}
		return;
	}
	if (strcmp(argv[1], "timeout") != 0) {
		printk("Usage: wom enter | wom timeout [minutes: 1-35791; 0=firmware default]\n");
		console_reject();
		return;
	}
	if (argc == 2) {
		uint16_t minutes = wom_timeout_get_minutes();
		if (!minutes) {
#if CONFIG_USE_ACTIVE_TIMEOUT && CONFIG_SLEEP_ON_ACTIVE_TIMEOUT && CONFIG_USE_IMU_WAKE_UP
			printk("Normal WOM timeout: %lld ms; legacy default is not representable "
			       "as 1-35791 whole minutes. Set a valid minute value to enable minute queries.\n",
			       (long long)wom_timeout_get_delay_ms());
#else
			printk("Normal WOM timeout is unavailable in this build.\n");
#endif
		} else {
			printk("Normal WOM timeout: %u minutes (low-activity wake timeout unchanged)\n", minutes);
		}
		return;
	}
	for (const char *p = argv[2]; *p; p++) {
		if (*p < '0' || *p > '9') {
			printk("Invalid minutes. Expected 1-35791, or 0 to restore the firmware default.\n");
			console_reject();
			return;
		}
	}
	long minutes;
	if (!parse_long_bounded(argv[2], 0, WOM_TIMEOUT_MAX_MINUTES, &minutes)) {
		printk("Invalid minutes. Expected 1-35791, or 0 to restore the firmware default.\n");
		console_reject();
		return;
	}
	int err = wom_timeout_set_minutes((uint16_t)minutes);
	if (err) {
		printk("Normal WOM timeout update failed: %d; setting unchanged.\n", err);
		console_reject();
	} else if (minutes == 0) {
		printk("Normal WOM timeout restored to firmware default: %lld ms "
		       "(low-activity wake timeout unchanged)\n",
		       (long long)wom_timeout_get_delay_ms());
	} else {
		printk("Normal WOM timeout saved: %ld minutes (low-activity wake timeout unchanged)\n", minutes);
	}
}

static void console_cmd_channel(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	long channel;
	if (!parse_long_bounded(argv[1], 0, 100, &channel)) {
		printk("Invalid channel. Must be a number between 0 and 100.\n");
		console_reject();
	} else {
		int err = channel_control_set((int)channel);
		if (err) {
			printk("Error: Channel update failed: %d (RAM/radio may already be updated).\n", err);
		} else {
			printk("RF channel saved to NVS: %d\n", (int)channel);
			printk("ESB reinitialized with channel %d\n", (int)channel);
		}
	}
}

static void console_cmd_clearchannel(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	printk("Clearing RF channel setting (restore default)\n");
	int err = channel_control_reset();
	if (err) {
		printk("Error: Channel reset failed: %d (RAM/radio may already be updated).\n", err);
	} else {
		printk("ESB reinitialized with default channel\n");
	}
}

static void console_cmd_radio(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	char *arg = argv[1];

	if (strcmp(arg, "off") == 0) {
		int err = esb_user_set_enabled(false);
		if (err) {
			printk("Error: ESB disable failed: %d\n", err);
		} else {
			printk("ESB radio disabled; sensor loop keeps running (diagnostic only)\n");
		}
	} else if (strcmp(arg, "on") == 0) {
		if (esb_user_set_enabled(true)) {
			printk("Error: ESB reinitialize failed\n");
		} else {
			printk("ESB radio reinitialized\n");
		}
	} else {
		printk("Invalid radio argument: %s (use on/off)\n", arg);
		console_reject();
	}
}

#if DFU_EXISTS
static void console_cmd_dfu(size_t argc, char **argv)
{
	char *arg = argc > 1 ? argv[1] : NULL;
	bool ota = false;

#if ADAFRUIT_BOOTLOADER
	// Subcommands:
	//   dfu      -> UF2 DFU (USB MSC/CDC)
	//   dfu ota  -> OTA DFU (BLE)
	char *mode = arg;

	if (mode && strcmp(mode, "ota") == 0) {
		ota = true;
		printk("Entering OTA DFU (BLE)...\n");
	} else if (mode == NULL) {
		printk("Entering UF2 DFU...\n");
	} else {
		printk("Error: Unknown DFU mode '%s'. Use: dfu [ota]\n", mode);
		console_reject();
		return;
	}

#else
	if (arg != NULL) {
		printk("Error: This bootloader does not support a DFU mode argument\n");
		console_reject();
		return;
	}
#endif

	printk("Entering DFU bootloader...\n");
	sys_enter_dfu(ota);
}
#endif

static void console_cmd_ping(size_t argc, char **argv)
{
	if (argc == 2 && strcmp(argv[1], "stats") != 0) {
		printk("Usage: ping [stats]\n");
		console_reject();
		return;
	}
	if (argc > 1 && strcmp(argv[1], "stats") == 0) {
		connection_print_ping_stats();
		return;
	}
	cmd_ping_start();
}

static void console_cmd_nvs(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	sys_nvs_stats();
}

#if CONFIG_THREAD_ANALYZER
static void console_cmd_stack(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);

	printk("Thread/ISR stack high-water usage:\n");
	thread_analyzer_print(0);
}
#endif

static void console_cmd_meow(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	print_meow();
}

#if ZC_DIAGNOSTICS
static void console_cmd_debug(size_t argc, char **argv)
{
	char *arg = argc > 1 ? argv[1] : NULL;

	uint32_t duration = 1; // Default 1 second
	if (arg) {
		long dur;
		if (parse_long_bounded(arg, 1, SENSOR_DEBUG_MAX_DURATION_SEC, &dur)) {
			duration = (uint32_t)dur;
		} else {
			printk(
				"Invalid duration (1-%us).\n",
				SENSOR_DEBUG_MAX_DURATION_SEC
			);
			console_reject();
			return;
		}
	}
	sensor_debug_start(duration);
}
#endif

#if CONFIG_VQF_BENCH
static void console_cmd_vqfbench(size_t argc, char **argv)
{
	char *arg = argc > 1 ? argv[1] : NULL;

	uint32_t iterations = 1000;
	if (arg) {
		long parsed;
		if (parse_long_bounded(arg, 1, 20000, &parsed)) {
			iterations = (uint32_t)parsed;
		} else {
			printk("Invalid iteration count (1-20000).\n");
			console_reject();
			return;
		}
	}
	uint32_t request = led_request_id();
	led_request_event(LED_OWNER_SENSOR, request, led_event_id(), LED_ACCEPTED);
	sensor_benchmark_active(true);
	vqf_run_benchmark(iterations);
	sensor_benchmark_active(false);
	led_request_event(LED_OWNER_SENSOR, request, led_event_id(), LED_SUCCESS);
}
#endif // CONFIG_VQF_BENCH

static void console_cmd_reset(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	char *arg = argv[1];

	if (strcmp(arg, "zro") == 0) {
		cmd_reset_zro();
	}
#if CONFIG_SENSOR_USE_ACCEL_CALIBRATION
	else if (strcmp(arg, "acc") == 0) {
		cmd_reset_acc();
	}
#endif
#if CONFIG_SENSOR_USE_MAGNETOMETER
	else if (strcmp(arg, "mag") == 0) {
		int err = sensor_calibration_clear_mag(NULL, true, true);
		if (err) {
			printk("Error: Magnetometer calibration reset rejected (%d)\n", err);
		}
	}
#endif
#if CONFIG_SENSOR_USE_SENS_CALIBRATION
	else if (strcmp(arg, "sens") == 0) {
		cmd_sens_reset();
	}
#endif
#if CONFIG_SENSOR_USE_TCAL
	else if (strcmp(arg, "tcal") == 0) {
		cmd_reset_tcal();
	}
#endif
	else if (strcmp(arg, "bat") == 0) {
		cmd_reset_bat();
	} else if (strcmp(arg, "fusion") == 0) {
		cmd_fusion_reset();
	} else if (strcmp(arg, "all") == 0) {
		if (console_reset_confirm()) {
			sys_clear();
		}
	} else {
		printk("Invalid argument\n");
		console_reject();
	}
}

static void console_cmd_tdma(size_t argc, char **argv)
{
	char *arg = argc > 1 ? argv[1] : NULL;

	if (arg && strcmp(arg, "on") == 0) {
		if (!console_require_args(argc, 2, 2, NULL)) {
			return;
		}
		int err = tdma_user_set_enabled(true);
		if (err) {
			printk("TDMA enable rejected: %d.\n", err);
		} else {
			printk("TDMA enabled\n");
		}
	} else if (arg && strcmp(arg, "off") == 0) {
		if (!console_require_args(argc, 2, 2, NULL)) {
			return;
		}
		int err = tdma_user_set_enabled(false);
		if (err) {
			printk("TDMA disable rejected: %d.\n", err);
		} else {
			printk("TDMA disabled\n");
		}
#if defined(CONFIG_TDMA_DIAGNOSTICS)
	} else if (arg && strcmp(arg, "capture") == 0) {
		char *state = argc > 2 ? argv[2] : NULL;
		if (argc > 3 || (state != NULL && strcmp(state, "on") != 0 && strcmp(state, "off") != 0)) {
			printk("Usage: tdma capture [on|off]\n");
			console_reject();
			return;
		}
		if (state && strcmp(state, "on") == 0) {
			int err = radio_capture_user_set_enabled(true);
			if (err) {
				printk("RADIO capture enable rejected: %d.\n", err);
			} else {
				printk("RADIO capture enabled\n");
			}
		} else if (state && strcmp(state, "off") == 0) {
			int err = radio_capture_user_set_enabled(false);
			if (err) {
				printk("RADIO capture disable rejected: %d.\n", err);
			} else {
				printk("RADIO capture disabled\n");
			}
		} else {
			printk("RADIO capture: %s\n", radio_capture_is_enabled() ? "enabled" : "disabled");
			radio_capture_print_stats();
		}
	} else if (arg && strcmp(arg, "stats") == 0) {
		tdma_print_stats();
#endif
	} else {
		if (argc != 1) {
			printk("Usage: tdma [on|off]\n");
			console_reject();
			return;
		}
		printk("TDMA: %s\n", tdma_is_enabled() ? "enabled" : "disabled");
	}
}

static void console_cmd_test(size_t argc, char **argv)
{
	char *arg = argc > 1 ? argv[1] : NULL;

	if (arg && strcmp(arg, "on") == 0) {
		if (!console_require_args(argc, 2, 2, NULL)) {
			return;
		}
		test_mode_user_set(true);
		printk("Test mode enabled\n");
	} else if (arg && strcmp(arg, "off") == 0) {
		if (!console_require_args(argc, 2, 2, NULL)) {
			return;
		}
		test_mode_user_set(false);
		printk("Test mode disabled\n");
	} else {
		if (argc != 1) {
			printk("Usage: test [on|off]\n");
			console_reject();
			return;
		}
		printk("Test mode: %s\n", test_mode_get() ? "enabled" : "disabled");
#ifdef ZC_BOARD_BL702S
		connection_print_pose_counts();
#endif
	}
}

#if !CONFIG_SENSOR_USE_MAGNETOMETER || !CONFIG_SENSOR_USE_SENS_CALIBRATION || !CONFIG_SENSOR_USE_TCAL || !CONFIG_VQF_BENCH || !DFU_EXISTS
static void console_cmd_unavailable(size_t argc, char **argv)
{
	ARG_UNUSED(argc);
	ARG_UNUSED(argv);
	printk("Command unavailable in this firmware\n");
	console_reject();
}
#endif


static const struct console_cmd console_cmds[] = {
	{"help", console_cmd_help, CONSOLE_QUERY, 1, 7, NULL},
	{"info", console_cmd_info, CONSOLE_QUERY, 1, 7, NULL},
#if CONFIG_CUSTOMER_INFO
	{"customer", console_cmd_customer, CONSOLE_QUERY, 1, 7, NULL},
#endif
	{"sensor", console_cmd_sensor, CONSOLE_QUERY, 1, 7, NULL},
	{"uptime", console_cmd_uptime, CONSOLE_QUERY, 1, 7, NULL},
	{"shutdown", console_cmd_shutdown, CONSOLE_MUTATION, 1, 1, NULL},
	{"reboot", console_cmd_reboot, CONSOLE_MUTATION, 1, 1, NULL},
	{"battery", console_cmd_battery, CONSOLE_QUERY, 1, 7, NULL},
	{"scan", console_cmd_scan, CONSOLE_MUTATION, 1, 1, NULL},
	{"calibrate", console_cmd_calibrate, CONSOLE_MUTATION, 1, 2, "Usage: calibrate [acc]\n"},
#if CONFIG_SENSOR_USE_SENS_CALIBRATION
	{"sens", console_cmd_sens, CONSOLE_MUTATION, 2, 7,
		"Error: Missing arguments. Use 'sens <x>,<y>,<z>', 'sens auto <x|y|z> [rev]', or 'sens reset'.\n"},
#else
	{"sens", console_cmd_unavailable, CONSOLE_MUTATION, 1, 7, NULL},
#endif
#if CONFIG_SENSOR_USE_TCAL
	{"tcal", console_cmd_tcal, CONSOLE_MIXED, 2, 7,
		"Error: Missing argument. Use: tcal <on|off|status|clear|dump|test temp|remove index|check|auto on|auto off|boot [on|off]>\n"},
#else
	{"tcal", console_cmd_unavailable, CONSOLE_MIXED, 1, 7, NULL},
#endif
	{"6-side", console_cmd_calibrate_acc_alias, CONSOLE_MUTATION, 1, 1,
		"Usage: calibrate acc (or 6-side without arguments)\n"},
#if CONFIG_SENSOR_USE_MAGNETOMETER
	{"mag", console_cmd_mag, CONSOLE_MIXED, 1, 3, NULL},
#else
	{"mag", console_cmd_unavailable, CONSOLE_MIXED, 1, 7, NULL},
#endif
	{"set", console_cmd_set, CONSOLE_MUTATION, 2, 2, NULL},
	{"pair", console_cmd_pair, CONSOLE_MUTATION, 1, 1, NULL},
	{"clear", console_cmd_clear, CONSOLE_MUTATION, 1, 1, NULL},
	{"channel", console_cmd_channel, CONSOLE_MUTATION, 2, 2, NULL},
	{"clearchannel", console_cmd_clearchannel, CONSOLE_MUTATION, 1, 1, NULL},
	{"wom", console_cmd_wom, CONSOLE_MIXED, 2, 3, NULL},
#if ZC_DIAGNOSTICS
	{"radio", console_cmd_radio, CONSOLE_MUTATION, 2, 2, NULL},
#endif
#if DFU_EXISTS
	{"dfu", console_cmd_dfu, CONSOLE_MUTATION, 1, 2, NULL},
#else
	{"dfu", console_cmd_unavailable, CONSOLE_MUTATION, 1, 7, NULL},
#endif
	{"ping", console_cmd_ping, CONSOLE_MIXED, 1, 2, "Usage: ping [stats]\n"},
#if ZC_DIAGNOSTICS
	{"nvs", console_cmd_nvs, CONSOLE_QUERY, 1, 7, NULL},
#endif
	{"meow", console_cmd_meow, CONSOLE_QUERY, 1, 7, NULL},
#if ZC_DIAGNOSTICS
	{"debug", console_cmd_debug, CONSOLE_MUTATION, 1, 2, NULL},
#endif
#if CONFIG_THREAD_ANALYZER
	{"stack", console_cmd_stack, CONSOLE_QUERY, 1, 7, NULL},
#endif
#if CONFIG_VQF_BENCH
	{"vqfbench", console_cmd_vqfbench, CONSOLE_MUTATION, 1, 2, NULL},
#else
	{"vqfbench", console_cmd_unavailable, CONSOLE_MUTATION, 1, 7, NULL},
#endif
	{"reset", console_cmd_reset, CONSOLE_MUTATION, 2, 2, NULL},
	{"tdma", console_cmd_tdma, CONSOLE_MIXED, 1, 7, NULL},
	{"test", console_cmd_test, CONSOLE_MIXED, 1, 7, NULL},
};

static const struct console_cmd *console_find_command(const char *name)
{
	for (size_t i = 0; i < ARRAY_SIZE(console_cmds); i++) {
		if (strcmp(name, console_cmds[i].name) == 0) {
			return &console_cmds[i];
		}
	}
	return NULL;
}

/* Query/mutation is determined by the actual subcommand, never by whether a
 * name contains 'test' or 'debug'. Malformed known mutations still get NO. */
static bool console_command_mutates(const struct console_cmd *command, size_t argc, char **argv)
{
	if (command->feedback != CONSOLE_MIXED) {
		return command->feedback == CONSOLE_MUTATION;
	}
	const char *subcommand = argc > 1 ? argv[1] : NULL;
	if (strcmp(command->name, "wom") == 0) {
		return argc != 2 || subcommand == NULL || strcmp(subcommand, "timeout") != 0;
	}
	if (strcmp(command->name, "tcal") == 0) {
		return subcommand == NULL || !(strcmp(subcommand, "status") == 0 || strcmp(subcommand, "dump") == 0 ||
			strcmp(subcommand, "export") == 0 || strcmp(subcommand, "check") == 0 || strcmp(subcommand, "test") == 0 ||
			(strcmp(subcommand, "boot") == 0 && argc == 2) ||
			(strcmp(subcommand, "heat") == 0 && argc > 2 && strcmp(argv[2], "status") == 0));
	}
	if (strcmp(command->name, "ping") == 0) {
		return subcommand == NULL || strcmp(subcommand, "stats") != 0;
	}
	if (strcmp(command->name, "tdma") == 0) {
		return subcommand != NULL && strcmp(subcommand, "stats") != 0 &&
			!(strcmp(subcommand, "capture") == 0 && argc == 2);
	}
	return subcommand != NULL; /* mag/test without arguments are readonly */
}

__attribute__((noinline)) void zc_console_run(void)
{
	while (1) {
		struct console_line_message message;
		if (k_msgq_get(&console_lines, &message, K_FOREVER) || message.session != session) continue;
		command_session = message.session;
		char *line = message.line;
		char *argv[8] = {NULL};
		char *command_name = line;
		while (isspace((unsigned char)*command_name)) {
			command_name++;
		}
		size_t argc = parse_args(line, argv, ARRAY_SIZE(argv));
		if (argc == 0) {
			console_reset_cancel();
			/* Token overflow preserves the first token in the line and the
			 * remaining parsed pointers; blank/noise lines remain silent. */
			strtolower(command_name);
			for (size_t i = 1; i < ARRAY_SIZE(argv) && argv[i] != NULL; i++) {
				strtolower(argv[i]);
			}
			const struct console_cmd *command = console_find_command(command_name);
#if CONFIG_SENSOR_USE_TCAL
			if (strcmp(command_name, "tcal") == 0 && argv[1] != NULL &&
			    strcmp(argv[1], "import") == 0) {
				sensor_tcal_backup_input_lost();
				printk("T-Cal import aborted: too many arguments.\n");
			}
#endif
			if (command != NULL) {
				console_feedback_enabled = console_command_mutates(command, ARRAY_SIZE(argv), argv);
				console_reject();
			}
			continue;
		}
		for (size_t i = 0; i < argc; i++) {
			strtolower(argv[i]);
		}
		if (argc != 2 || strcmp(argv[0], "reset") != 0 || strcmp(argv[1], "all") != 0) {
			console_reset_cancel();
		}

		const struct console_cmd *command = console_find_command(argv[0]);
		if (command != NULL) {
			console_feedback_enabled = console_command_mutates(command, argc, argv);
			if (console_require_args(argc, command->argc_min, command->argc_max, command->usage)) {
				command->fn(argc, argv);
			}
		} else {
			printk("Unknown command\n");
		}
	}
}

#endif
