/*
	QST QMI8658A driver for the DangoFBT-Tracker sensor framework.

	6DOF FIFO (stream mode, 12-byte accel+gyro records, little-endian), full-scale fixed at
	16 g / 2048 dps. In 6DOF mode both sensors run at the gyro ODR (7174.4 Hz / 2^n).
	FIFO reads use the CTRL9 REQ_FIFO handshake; the INT pins are not used (polled loop).

	SlimeVR Code is placed under the MIT license
*/
#include <math.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "QMI8658.h"
#include "sensor/interface.h"
#include "sensor/sensor_none.h"

#define PACKET_SIZE 12
#define QMI_AFS_16G 3
#define QMI_GFS_2048DPS 7
#define QMI_ODR_6DOF_BASE 7174.4f
#define QMI_ODR_CODES 9 /* 0: 7174.4 Hz ... 8: 28.0 Hz */

static const float accel_sensitivity = 16.0f / 32768.0f;  // 2048 LSB/g
static const float gyro_sensitivity = 2048.0f / 32768.0f; // 16 LSB/dps

static uint8_t last_odr = 0xff;
static uint8_t last_en = 0xff;

LOG_MODULE_REGISTER(QMI8658, LOG_LEVEL_INF);

/* BL702-PORT-DEBUG (temporary) */
static int qmi_dbg_step[10];
static uint8_t qmi_dbg_st_last;
static int qmi_dbg_reset_ms, qmi_dbg_ctrl9_ms;
static uint8_t qmi_dbg_cnt[2];
static uint32_t qmi_dbg_nonzero, qmi_dbg_maxpk;
static uint32_t qmi_dbg_fifo_reads, qmi_dbg_fifo_packets, qmi_dbg_ctrl9_fail;
static int qmi_read(uint8_t reg, uint8_t *buf, uint32_t len);
void zc_qmi_dump(void)
{
	uint8_t r[16] = {0};
	for (int i = 0; i < 9; i++) {
		ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, 0x02 + i, &r[i]);
	}
	uint8_t st[3] = {0};
	for (int i = 0; i < 3; i++) {
		ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, 0x2D + i, &st[i]);
	}
	printk("  qmi steps");
	for (int i = 1; i < 10; i++) {
		printk(" %d", qmi_dbg_step[i]);
	}
	printk(" | ctrl1..9 %02x %02x %02x %02x %02x %02x %02x %02x %02x | statusint %02x status0 %02x status1 %02x\n", r[0], r[1],
	       r[2], r[3], r[4], r[5], r[6], r[7], r[8], st[0], st[1], st[2]);
	uint8_t f[4] = {0}, d[12] = {0};
	for (int i = 0; i < 4; i++) {
		ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, 0x13 + i, &f[i]);
	}
	qmi_read(QMI8658_AX_L, d, 12);
	printk("  qmi fifo regs wtm %02x ctrl %02x cnt %02x st %02x | last cnt %02x st %02x nonzero %u maxpk %u | a %d %d %d g %d %d %d\n",
	       f[0], f[1], f[2], f[3], qmi_dbg_cnt[0], qmi_dbg_cnt[1], (unsigned)qmi_dbg_nonzero, (unsigned)qmi_dbg_maxpk,
	       (int16_t)(d[0] | d[1] << 8), (int16_t)(d[2] | d[3] << 8), (int16_t)(d[4] | d[5] << 8),
	       (int16_t)(d[6] | d[7] << 8), (int16_t)(d[8] | d[9] << 8), (int16_t)(d[10] | d[11] << 8));
	printk("  qmi fifo reads %u packets %u ctrl9 fail %u last st %02x reset ms %d ctrl9 ms %d\n", (unsigned)qmi_dbg_fifo_reads,
	       (unsigned)qmi_dbg_fifo_packets, (unsigned)qmi_dbg_ctrl9_fail, qmi_dbg_st_last, qmi_dbg_reset_ms, qmi_dbg_ctrl9_ms);
}

/*
 * BL702's I2C controller cannot take more than 8 bytes per read without risking an RX FIFO
 * overflow (see platform/src/zc_i2c.c), so longer reads are split. FIFO_DATA does not
 * auto-increment; every other register does.
 */
#define QMI_READ_CHUNK 8
static int qmi_read(uint8_t reg, uint8_t *buf, uint32_t len)
{
	int err = 0;
	for (uint32_t off = 0; off < len && !err; off += QMI_READ_CHUNK) {
		uint32_t n = len - off > QMI_READ_CHUNK ? QMI_READ_CHUNK : len - off;
		err = ssi_burst_read(SENSOR_INTERFACE_DEV_IMU, reg == QMI8658_FIFO_DATA ? reg : (uint8_t)(reg + off), buf + off, n);
	}
	return err;
}

static int qmi_ctrl9_cmd_wait(uint8_t cmd, int extra_ms)
{
	int err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, QMI8658_CTRL9, cmd);
	if (err) {
		return err;
	}
	uint8_t st = 0;
	for (int i = 0; i < 200; i++) { // CmdDone is typically set within tens of us
		err = ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, QMI8658_STATUSINT, &st);
		if (err || (st & 0x80)) {
			break;
		}
		k_busy_wait(10);
	}
	/* right after the sensors are enabled the command is only served once they have started */
	for (int i = 0; i < extra_ms && !err && !(st & 0x80); i++) {
		k_msleep(1);
		err = ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, QMI8658_STATUSINT, &st);
		qmi_dbg_ctrl9_ms = i + 1;
	}
	if (err) {
		return err;
	}
	if (!(st & 0x80)) {
		qmi_dbg_st_last = st;
		qmi_dbg_ctrl9_fail++;
		return -ETIMEDOUT;
	}
	err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, QMI8658_CTRL9, QMI8658_CMD_ACK);
	for (int i = 0; i < 200 && !err; i++) {
		err = ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, QMI8658_STATUSINT, &st);
		if (!(st & 0x80)) {
			break;
		}
		k_busy_wait(10);
	}
	return err;
}

static int qmi_ctrl9_cmd(uint8_t cmd)
{
	return qmi_ctrl9_cmd_wait(cmd, 0);
}

static uint8_t qmi_select_odr(float period_s, float *actual_period_s)
{
	float rate = 1.0f / period_s;
	uint8_t code = QMI_ODR_CODES - 1;
	/* fastest code that is still >= the requested rate, else the slowest */
	for (int c = QMI_ODR_CODES - 1; c >= 0; c--) {
		if (QMI_ODR_6DOF_BASE / (float)(1 << c) >= rate) {
			code = (uint8_t)c;
			break;
		}
		code = 0;
	}
	*actual_period_s = (float)(1 << code) / QMI_ODR_6DOF_BASE;
	return code;
}

/* The first write after the oscillator/interface change in CTRL1 can be NACKed: retry briefly. */
static int qmi_write_retry(uint8_t reg, uint8_t value)
{
	int err = -EIO;
	for (int i = 0; i < 5 && err; i++) {
		k_msleep(1);
		err = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, reg, value);
		if (err) {
			LOG_WRN("reg 0x%02x write retry %d err %d", reg, i, err);
		}
	}
	return err;
}

int qmi_init(float clock_rate, float accel_period_s, float gyro_period_s, float *accel_actual_period_s,
             float *gyro_actual_period_s)
{
	ARG_UNUSED(clock_rate); // no external clock input
	int err = 0;
	int step;
#define QMI_STEP(n, call) do { step = (call); if (step) { LOG_ERR("init step %d err %d", n, step); err |= step; qmi_dbg_step[n] = step; } } while (0)
	QMI_STEP(1, ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, QMI8658_RESET, 0xB0));
	uint8_t done = 0;
	int waited = 0;
	for (; waited < 300 && done != 0x80; waited += 5) { // the device NACKs / ignores writes until the reset completes
		k_msleep(5);
		if (ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, QMI8658_RESET_DONE, &done)) {
			done = 0;
		}
	}
	if (done != 0x80) {
		LOG_WRN("Reset done flag 0x%02x", done);
	}
	// CTRL1: address auto-increment, little-endian, INT pins disabled, oscillator on
	uint8_t ctrl1 = 0;
	for (int i = 0; i < 20 && ctrl1 != 0x40; i++) {
		step = ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, QMI8658_CTRL1, 0x40);
		k_msleep(2);
		ssi_reg_read_byte(SENSOR_INTERFACE_DEV_IMU, QMI8658_CTRL1, &ctrl1);
		waited += 2;
	}
	qmi_dbg_reset_ms = waited;
	QMI_STEP(3, ctrl1 == 0x40 ? 0 : -EIO);
	// CTRL5: low-pass filters, mode 3 (13.37% of ODR) on both sensors
	QMI_STEP(4, qmi_write_retry(QMI8658_CTRL5, 0x77));
	// CTRL8: CTRL9 handshake through STATUSINT.bit7 (INT1 is not used)
	QMI_STEP(9, qmi_write_retry(0x09, 0x80));
	last_odr = 0xff;
	last_en = 0xff;
	QMI_STEP(5, qmi_update_odr(accel_period_s, gyro_period_s, accel_actual_period_s, gyro_actual_period_s));
	// FIFO: stream mode, 128 samples (1536 bytes), watermark unused
	QMI_STEP(6, ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, QMI8658_FIFO_WTM_TH, 0x01));
	QMI_STEP(7, ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, QMI8658_FIFO_CTRL, 0x0E));
	QMI_STEP(8, qmi_ctrl9_cmd_wait(QMI8658_CMD_RST_FIFO, 500));
#undef QMI_STEP
	return (err < 0 ? err : (err ? -EIO : 0));
}

void qmi_shutdown(void)
{
	last_odr = 0xff;
	last_en = 0xff;
	ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, QMI8658_CTRL7, 0x00); // sensors off
	ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, QMI8658_CTRL1, 0x01); // oscillator off
}

void qmi_update_fs(float accel_range, float gyro_range, float *accel_actual_range, float *gyro_actual_range)
{
	ARG_UNUSED(accel_range);
	ARG_UNUSED(gyro_range);
	*accel_actual_range = 16;
	*gyro_actual_range = 2048;
}

int qmi_update_odr(float accel_period_s, float gyro_period_s, float *accel_actual_period_s,
                   float *gyro_actual_period_s)
{
	bool accel_on = accel_period_s > 0 && accel_period_s != INFINITY;
	bool gyro_on = gyro_period_s > 0 && gyro_period_s != INFINITY;
	float period = 0;
	uint8_t odr = 0;
	if (gyro_on || accel_on) {
		/* 6DOF: one ODR for both; follow the faster requested channel */
		float want = gyro_on ? gyro_period_s : accel_period_s;
		if (gyro_on && accel_on && accel_period_s < gyro_period_s) {
			want = accel_period_s;
		}
		odr = qmi_select_odr(want, &period);
	}
	uint8_t en = (accel_on ? 0x01 : 0) | (gyro_on ? 0x02 : 0);
	*accel_actual_period_s = accel_on ? period : 0;
	*gyro_actual_period_s = gyro_on ? period : 0;
	if (odr == last_odr && en == last_en) {
		return 0;
	}
	int err = 0;
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, QMI8658_CTRL7, 0x00); // disable while reconfiguring
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, QMI8658_CTRL2, QMI_AFS_16G << 4 | odr);
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, QMI8658_CTRL3, QMI_GFS_2048DPS << 4 | odr);
	err |= ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, QMI8658_CTRL7, en);
	if (err) {
		last_odr = 0xff;
		last_en = 0xff;
		return err < 0 ? err : -EIO;
	}
	last_odr = odr;
	last_en = en;
	return 0;
}

uint16_t qmi_fifo_read(uint8_t *data, uint16_t capacity_bytes)
{
	uint8_t st[2];
	if (ssi_burst_read(SENSOR_INTERFACE_DEV_IMU, QMI8658_FIFO_SMPL_CNT, st, 2)) {
		return 0;
	}
	uint32_t bytes = 2u * (((uint32_t)(st[1] & 0x03) << 8) | st[0]);
	if (st[1] & 0x20) {
		LOG_DBG("FIFO overflow");
	}
	qmi_dbg_fifo_reads++;
	uint16_t packets = (uint16_t)(bytes / PACKET_SIZE);
	qmi_dbg_cnt[0] = st[0];
	qmi_dbg_cnt[1] = st[1];
	if (packets) {
		qmi_dbg_nonzero++;
		if (packets > qmi_dbg_maxpk) {
			qmi_dbg_maxpk = packets;
		}
	}
	if (packets > capacity_bytes / PACKET_SIZE) {
		packets = capacity_bytes / PACKET_SIZE;
	}
	if (packets == 0) {
		return 0;
	}
	if (qmi_ctrl9_cmd(QMI8658_CMD_REQ_FIFO)) {
		return 0;
	}
	int err = qmi_read(QMI8658_FIFO_DATA, data, packets * PACKET_SIZE);
	// leave FIFO read mode (FIFO_RD_MODE = 0), keep stream mode / 128 samples
	ssi_reg_write_byte(SENSOR_INTERFACE_DEV_IMU, QMI8658_FIFO_CTRL, 0x0E);
	if (!err) {
		qmi_dbg_fifo_packets += packets;
	}
	return err ? 0 : packets;
}

static void qmi_decode(const uint8_t *p, float s, float out[3])
{
	for (int i = 0; i < 3; i++) {
		out[i] = (float)(int16_t)(p[2 * i] | (p[2 * i + 1] << 8)) * s;
	}
}

int qmi_fifo_process(uint16_t index, uint8_t *data, float a[3], float g[3])
{
	const uint8_t *p = &data[index * PACKET_SIZE];
	qmi_decode(p, accel_sensitivity, a);
	qmi_decode(p + 6, gyro_sensitivity, g);
	return SENSOR_FIFO_ACCEL | SENSOR_FIFO_GYRO;
}

void qmi_accel_read(float a[3])
{
	uint8_t raw[6];
	if (ssi_burst_read(SENSOR_INTERFACE_DEV_IMU, QMI8658_AX_L, raw, 6)) {
		a[0] = a[1] = a[2] = 0;
		return;
	}
	qmi_decode(raw, accel_sensitivity, a);
}

void qmi_gyro_read(float g[3])
{
	uint8_t raw[6];
	if (ssi_burst_read(SENSOR_INTERFACE_DEV_IMU, QMI8658_GX_L, raw, 6)) {
		g[0] = g[1] = g[2] = 0;
		return;
	}
	qmi_decode(raw, gyro_sensitivity, g);
}

float qmi_temp_read(void)
{
	uint8_t raw[2];
	if (ssi_burst_read(SENSOR_INTERFACE_DEV_IMU, QMI8658_TEMP_L, raw, 2)) {
		return 999;
	}
	return (float)(int8_t)raw[1] + (float)raw[0] / 256.0f;
}

uint8_t qmi_setup_DRDY(uint16_t threshold)
{
	ARG_UNUSED(threshold);
	return 0; // INT pins not wired into the loop: polled
}

uint8_t qmi_setup_WOM(void)
{
	return 0; // wake-on-motion not implemented
}

const sensor_imu_t sensor_imu_qmi8658 = {*qmi_init,
                                         *qmi_shutdown,

                                         *qmi_update_fs,
                                         *qmi_update_odr,

                                         *qmi_fifo_read,
                                         *qmi_fifo_process,
                                         *qmi_accel_read,
                                         *qmi_gyro_read,
                                         *qmi_temp_read,

                                         *qmi_setup_DRDY,
                                         *qmi_setup_WOM,

                                         *imu_none_ext_setup};
