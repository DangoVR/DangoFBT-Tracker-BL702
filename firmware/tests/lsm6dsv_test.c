/* Production SSI and LSM6DSV over a synchronous BL702S SPI model. */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#define ZC_BOARD_BL702S 1
#define CONFIG_SENSOR_USE_MAGNETOMETER 1
#define LSM6DSV_SHUB_EXTERNAL_PULLUPS 1
#define ZCOMPAT_KERNEL_H_
#define ZCOMPAT_LOGGING_LOG_H_
#define LOG_MODULE_REGISTER(...)
#define LOG_ERR(...) ((void)(0 && printf(__VA_ARGS__)))
#define LOG_WRN LOG_ERR
#define LOG_INF LOG_ERR
#define LOG_DBG LOG_ERR
#define k_msleep(ms) ((void)0)
#define k_usleep(us) ((void)0)
#define k_uptime_get() 0
#include "sensor/imu/LSM6DSV.h"
#define i2c_write_dt(...) (-ENOTSUP)
#define i2c_read_dt(...) (-ENOTSUP)
#define i2c_write_read_dt(...) (-ENOTSUP)
#define i2c_burst_write_dt(...) (-ENOTSUP)
#include "sensor/interface.c"
#include "sensor/imu/LSM6DSV.c"

static struct spi_dt_spec imu;
static uint8_t regs[128] = {[LSM6DSV_WHO_AM_I] = 0x70};
static uint8_t fifo[148][7];
static unsigned queued, popped, data_reads, transfers, gaps;
static size_t prefix = 1;
static bool overrun, fail_read;

void sensor_gyro_report_discontinuity(void) { gaps++; }

int spi_transceive_dt(const struct spi_dt_spec *spec, const struct spi_buf_set *tx, const struct spi_buf_set *rx)
{
	assert(spec == &imu && tx);
	transfers++;
	const uint8_t *out = tx->buffers[0].buf;
	uint8_t reg = out[0] & 0x7f;
	if (!rx) {
		assert(out[0] == reg);
		if (tx->count == 1) {
			assert(tx->buffers[0].len == 2);
			regs[reg] = out[1];
		} else {
			assert(tx->count == 2 && tx->buffers[0].len == 1);
			memcpy(regs + reg, tx->buffers[1].buf, tx->buffers[1].len);
		}
		return 0;
	}
	assert(tx->count == 1 && (out[0] & 0x80));
	uint8_t *dst = rx->buffers[0].buf;
	size_t n = rx->buffers[0].len;
	if (rx->count == 1) {
		assert(n > prefix && n <= 24 && tx->buffers[0].len == n);
		for (size_t i = 1; i < n; ++i) assert(out[i] == 0xff);
		memset(dst, 0xaa, prefix);
		dst += prefix;
		n -= prefix;
	} else {
		assert(rx->count == 2 && tx->buffers[0].len == 1 && n == prefix);
		dst = rx->buffers[1].buf;
		n = rx->buffers[1].len;
		assert(n + prefix > 24);
	}
	if (reg == LSM6DSV_FIFO_STATUS1) {
		assert(n == 2);
		dst[0] = queued - popped;
		dst[1] = overrun && popped == queued ? LSM6DSV_FIFO_OVR_LATCHED : 0;
	} else if (reg == LSM6DSV_FIFO_DATA_OUT_TAG) {
		assert(n % 7 == 0 && n / 7 <= queued - popped);
		memcpy(dst, (const uint8_t *)fifo + popped * 7, n);
		popped += n / 7;
		data_reads++;
	} else {
		memcpy(dst, regs + reg, n);
	}
	return fail_read ? -EIO : 0;
}

static void test_prefix(void)
{
	uint8_t buf[17];
	prefix = 8;
	assert(!sensor_interface_spi_configure(0, 1000000, 7));
	assert(sensor_interface_spi_configure(0, 2000000, 9) == -EMSGSIZE);
	assert(imu.config.frequency == 1000000);
	assert(ssi_write_read(0, buf, 2, buf, 1) == -EMSGSIZE);
	assert(ssi_write_read(0, buf, SIZE_MAX, buf, 1) == -EMSGSIZE);
	assert(!transfers);
	assert(!ssi_burst_read(0, LSM6DSV_WHO_AM_I, buf, 16) && buf[0] == 0x70);
	assert(!ssi_burst_read(0, LSM6DSV_WHO_AM_I, buf, 17) && buf[0] == 0x70);
	fail_read = true;
	buf[0] = 0x55;
	assert(ssi_reg_read_byte(0, LSM6DSV_WHO_AM_I, buf) == -EIO && buf[0] == 0x55);
	fail_read = false;
	prefix = 1;
	assert(!sensor_interface_spi_configure(0, 10000000, 0));
}

static void test_standby(void)
{
	float a, g;
	assert(!lsm_update_odr(0, INFINITY, &a, &g) && !g);
	assert(regs[LSM6DSV_CTRL2] == 0x42 && !regs[LSM6DSV_FIFO_CTRL3]);
	assert(!lsm_update_odr(.01f, .0025f, &a, &g) && g > 0);
	assert(regs[LSM6DSV_FIFO_CTRL3] == 0x86 && lsm_setup_DRDY(3));
	assert(regs[LSM6DSV_COUNTER_BDR_REG1] == 0x20);
	assert(!lsm_update_odr(.01f, INFINITY, &a, &g) && !g);
	assert(regs[LSM6DSV_CTRL2] == 0x48 && regs[LSM6DSV_FIFO_CTRL3] == 6);
	assert(lsm_setup_DRDY(3) && !regs[LSM6DSV_COUNTER_BDR_REG1]);
	assert(!lsm_update_odr(0, 0, &a, &g) && !regs[LSM6DSV_CTRL2]);
	assert(!lsm_update_odr(0, INFINITY, &a, &g) && regs[LSM6DSV_CTRL2] == 0x42);
	assert(!lsm_setup_DRDY(3) && !regs[LSM6DSV_INT1_CTRL]);
}

static void test_fifo(void)
{
	float a, g;
	uint8_t buf[1024], frame[9];
	assert(!lsm_init(0, .01f, .0025f, &a, &g));
	assert(lsm_ext_read_frame(0x30, 0, 0, 1, frame, 9) == -EAGAIN);
	/* One hub frame straddles the tracker's 146-packet buffer boundary. */
	for (unsigned i = 0; i < 145; ++i) {
		fifo[i][0] = LSM6DSV_TAG_GYRO_NC << 3;
		fifo[i][1] = i;
	}
	fifo[145][0] = LSM6DSV_TAG_SENSORHUB_SLAVE0 << 3;
	fifo[146][0] = LSM6DSV_TAG_SENSORHUB_SLAVE1 << 3;
	memcpy(fifo[145] + 1, "abcdef", 6);
	memcpy(fifo[146] + 1, "ghi", 3);
	fifo[147][0] = LSM6DSV_TAG_ACCEL_NC << 3;
	queued = 148;
	assert(!lsm_fifo_read(buf, 6) && !data_reads);
	assert(lsm_fifo_read(buf, sizeof(buf)) == 145 && popped == 146 && data_reads == 1);
	assert(!memcmp(buf, fifo, 145 * 7) && !lsm_ext_frame_ready());
	assert(lsm_fifo_read(buf, sizeof(buf)) == 1 && popped == 148 && data_reads == 2);
	assert(!memcmp(buf, fifo[147], 7) && lsm_ext_frame_ready() && !gaps);
	assert(!lsm_ext_read_frame(0x30, 0, 0, 1, frame, 9) && !memcmp(frame, "abcdefghi", 9));
	/* Even a short, coalesced read must not publish a torn hub group. */
	popped = 145;
	overrun = true;
	assert(!lsm_fifo_read(buf, sizeof(buf)) && data_reads == 3 && gaps == 1 && !lsm_ext_frame_ready());
}

int main(void)
{
	sensor_interface_register_sensor_imu_spi(&imu);
	test_prefix();
	test_standby();
	test_fifo();
}
