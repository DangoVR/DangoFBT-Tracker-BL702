"""Exercise the firmware's static sensor and battery paths without FreeRTOS."""
from pathlib import Path
import subprocess
import tempfile

port = Path(__file__).resolve().parents[1]
tracker = port / 'fork/tracker/src'


def section(path, start, end):
    source = (tracker / path).read_text()
    a = source.index(start)
    return source[a:source.index(end, a)]


def function(path, start):
    return section(path, start, '\n}') + '\n}\n'


sensor = 'sensor/sensor.c'
qmi = 'sensor/imu/QMI8658.c'
dsm = 'sensor/imu/LSM6DSM.c'
power = 'system/power_battery.c'
battery = 'system/battery_tracker.c'

model = r'''
#include <assert.h>
#include <stdlib.h>
#define ZCOMPAT_KERNEL_H_
#define CONFIG_SENSOR_USE_MAGNETOMETER 1
#define LOG_DBG(...)
#define LOG_WRN(...)
#define LOG_INF(...)
#define LOG_ERR(...)
#define LOG_MODULE_REGISTER(...)
#include "sensor/imu/LSM6DSV.h"
#include "sensor/imu/icm_hires.h"
#include "system/test_mode.h"
#include "util.c"
static unsigned calibrated;
static const float gyro_actual_time = 0.0025f;
static bool sensor_calibration_process_gyro(float *g, float dt, float *delta) {
    assert(g[0] == 0 && g[1] == 0 && g[2] == 0 && dt == gyro_actual_time);
    calibrated++;
    g[0] -= 0.25f;
    memset(delta, 0, 3 * sizeof(float));
    return false;
}
static void feed_calibrated_gyro(float *g, float dt, int *n) {
    assert(g[0] == -0.25f && dt == gyro_actual_time);
    ++*n;
}
#define sensor_reject_gyro_sample() abort()
#define feed_accel_sample(a, sum, n) (++*(n))
static const sensor_fusion_t *sensor_fusion;
static bool sensor_fusion_init;
static sensor_imu_t imu;
static const sensor_imu_t *sensor_imu = &imu;
static uint8_t sensor_fifo_raw_buffer[64];
#define PACKET_SIZE 7
static uint8_t lsm_unknown_tag_count, chip_who_am_i = 0x70;
#define lsm_fifo_resync(...) abort()
#define LSM6DSV_UNKNOWN_TAG_RESYNC_THRESHOLD 4
float accel_sensitivity = 1, gyro_sensitivity = 1;
''' + section(
    'sensor/imu/LSM6DSV.c', 'static void lsm_decode_accel', 'void lsm_accel_read') + section(
    dsm, 'enum dsm_sample_kind', 'static struct {') + function(dsm, 'static int lsm6dsm_fifo_process') + r'''
#undef PACKET_SIZE
#define PACKET_SIZE 12
''' + section(qmi, 'static void qmi_decode', 'void qmi_accel_read') + section(
    sensor, 'typedef struct {\n\tuint32_t sensor_epoch;', '/* Persistent per-frame') + function(
    sensor, 'static void feed_gyro_sample(') + function(sensor, 'static void sensor_loop_process_fifo(') + r'''
static void check_channels(void) {
    sensor_loop_frame_t f = {.packets = 5};
    imu.fifo_process = lsm_fifo_process;
    uint8_t tags[] = {LSM6DSV_TAG_GYRO_NC, LSM6DSV_TAG_TEMP, LSM6DSV_TAG_ACCEL_NC,
                      LSM6DSV_TAG_TIMESTAMP, LSM6DSV_TAG_GYRO_NC};
    for (unsigned i = 0; i < sizeof(tags); i++) sensor_fifo_raw_buffer[7*i] = tags[i] << 3;
    sensor_loop_process_fifo(&f);
    assert(f.processed_packets == 3 && f.a_count == 1 && f.g_count == 2 && calibrated == 2);
    memset(sensor_fifo_raw_buffer, 0, sizeof(sensor_fifo_raw_buffer));
    imu.fifo_process = qmi_fifo_process;
    f.packets = 2;
    sensor_loop_process_fifo(&f);
    assert(f.processed_packets == 2 && f.a_count == 2 && f.g_count == 2 && calibrated == 4);
    imu.fifo_process = lsm6dsm_fifo_process;
    sensor_fifo_raw_buffer[0] = DSM_SAMPLE_ACCEL;
    sensor_fifo_raw_buffer[7] = DSM_SAMPLE_GYRO;
    sensor_loop_process_fifo(&f);
    assert(f.a_count == 1 && f.g_count == 1 && calibrated == 5);
    uint8_t packet[20] = {0x78};
    float a[3], g[3];
    assert(icm_hires_decode(packet, 1, 1, a, g) == (SENSOR_FIFO_ACCEL | SENSOR_FIFO_GYRO));
    packet[1] = packet[3] = packet[5] = 0x80;
    assert(icm_hires_decode(packet, 1, 1, a, g) == SENSOR_FIFO_GYRO);
    packet[7] = packet[9] = packet[11] = 0x80;
    assert(!icm_hires_decode(packet, 1, 1, a, g));
}
static int owner, other, sensor_thread_id, main_suspended, sensor_thread_role;
static int *sensor_suspend_owner = &owner, *current = &other;
static int64_t last_mag_fusion_ticks;
static bool ota_sensor_locked;
#define k_current_get() current
#define atomic_get(p) (*(p))
#define atomic_clear(p) (*(p) = 0)
#define k_mutex_lock(...)
#define k_mutex_unlock(...)
#define k_sem_give(...) assert(!last_mag_fusion_ticks)
#define tracker_events_sensor_invalidate(...)
#define tracker_events_notify()
#define SENSOR_THREAD_LOOP 1
#define watchdog_resume(...)
#define sensor_calibration_set_consumer_ready(...)
#define sys_power_policy_unlock()
''' + function(sensor, 'void main_imu_resume(void)\n{') + r'''
#include <zephyr/sys/util.h>
#define NRFX_ABS abs
''' + section(power, '#if DT_NODE_HAS_STATUS', 'bool power_battery_update_plugged_state') + function(
    power, 'static bool update_battery(') + section(battery, 'static const int32_t default_battery_pptt_curve',
    'static bool battery_pptt_is_valid') + function(battery, 'static int32_t get_interval_span(') + function(
    battery, 'static uint64_t extrapolate_runtime(') + r'''
static uint32_t present, reads;
static uint64_t read_interval(uint8_t i, uint64_t *out) {
    assert(!(reads & (1u << i)));
    reads |= 1u << i;
    if (!(present & (1u << i))) return 0;
    return *out = (uint64_t)(i + 1) * get_interval_span(i);
}
static void check_battery(void) {
    for (int i = 0; i <= 10000; ++i) {
        reset_battery_filter();
        samples = 1;
        assert(update_battery(i));
        assert(current_battery_pptt == (i < 100 ? 0 : (i - 100) * 100 / 99));
    }
    assert(!update_battery(-1) && !update_battery(10001));
    assert(!extrapolate_runtime(read_interval, 0) && reads == 0x7ffff);
    reads = 0; present = 4;
    assert(extrapolate_runtime(read_interval, 3) == 3000 && reads == 0x7ffff);
    reads = 0; present = 5;
    assert(extrapolate_runtime(read_interval, 7) == 3600 && reads == 7);
    reads = 0; present = 0x7ffff;
    assert(extrapolate_runtime(read_interval, 7) == 3600 && reads == 7);
}
static uint16_t target_tps;
#define test_mode_effective_tps() target_tps
''' + function('system/test_mode.c', 'int test_mode_min_send_interval_ms(') + r'''
int main(void) {
    check_channels();
    last_mag_fusion_ticks = 123;
    main_suspended = 1;
    main_imu_resume();
    assert(main_suspended && last_mag_fusion_ticks == 123);
    current = &owner;
    main_imu_resume();
    assert(!main_suspended && !last_mag_fusion_ticks);
    assert(test_mode_min_send_interval_ms() == 500);
    target_tps = 100;
    assert(test_mode_min_send_interval_ms() == 10);
    check_battery();
}
'''

with tempfile.TemporaryDirectory() as tmp:
    test = Path(tmp) / 'tracker.c'
    exe = Path(tmp) / 'tracker'
    test.write_text(model)
    subprocess.run(['cc', '-std=c11', '-O2', '-I', tracker, '-I', port / 'platform/include/tracker',
                    '-I', port / 'zcompat/include', '-I', port / 'platform/include', test, '-lm', '-o', exe], check=True)
    subprocess.run([exe], check=True)
print('Tracker FIFO, resume, heartbeat and battery paths passed')
