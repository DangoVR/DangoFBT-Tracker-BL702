/* Subset of Zephyr's I2C API (zephyr/drivers/i2c.h) for the BL702 port (platform zc_i2c.c). */
#ifndef ZCOMPAT_DRIVERS_I2C_H_
#define ZCOMPAT_DRIVERS_I2C_H_
#include <stddef.h>
#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>

#define I2C_SPEED_STANDARD 1U
#define I2C_SPEED_FAST 2U
#define I2C_SPEED_FAST_PLUS 3U
#define I2C_SPEED_SHIFT 1U
#define I2C_SPEED_SET(speed) (((speed) << I2C_SPEED_SHIFT) & (0x7U << I2C_SPEED_SHIFT))
#define I2C_MODE_CONTROLLER BIT(4)

#define I2C_MSG_WRITE (0U << 0U)
#define I2C_MSG_READ BIT(0)
#define I2C_MSG_STOP BIT(1)
#define I2C_MSG_RESTART BIT(2)

struct i2c_msg {
    uint8_t *buf;
    uint32_t len;
    uint8_t flags;
};

struct i2c_dt_spec {
    const struct device *bus;
    uint16_t addr;
};

#define I2C_DT_SPEC_GET(node) { .bus = DEVICE_DT_GET(DT_BUS(node)), .addr = DT_REG_ADDR(node) }

int i2c_configure(const struct device *dev, uint32_t dev_config);
int i2c_transfer(const struct device *dev, struct i2c_msg *msgs, uint8_t num_msgs, uint16_t addr);
int i2c_write(const struct device *dev, const uint8_t *buf, uint32_t num_bytes, uint16_t addr);
int i2c_read(const struct device *dev, uint8_t *buf, uint32_t num_bytes, uint16_t addr);
int i2c_write_read(const struct device *dev, uint16_t addr, const void *write_buf, size_t num_write, void *read_buf,
                   size_t num_read);

static inline int i2c_burst_read(const struct device *dev, uint16_t dev_addr, uint8_t start_addr, uint8_t *buf,
                                 uint32_t num_bytes)
{
    return i2c_write_read(dev, dev_addr, &start_addr, 1, buf, num_bytes);
}
int i2c_burst_write(const struct device *dev, uint16_t dev_addr, uint8_t start_addr, const uint8_t *buf,
                    uint32_t num_bytes);
static inline int i2c_reg_read_byte(const struct device *dev, uint16_t dev_addr, uint8_t reg_addr, uint8_t *value)
{
    return i2c_write_read(dev, dev_addr, &reg_addr, 1, value, 1);
}
static inline int i2c_reg_write_byte(const struct device *dev, uint16_t dev_addr, uint8_t reg_addr, uint8_t value)
{
    uint8_t tx[2] = { reg_addr, value };
    return i2c_write(dev, tx, 2, dev_addr);
}

static inline bool i2c_is_ready_dt(const struct i2c_dt_spec *spec) { return device_is_ready(spec->bus); }
static inline int i2c_write_dt(const struct i2c_dt_spec *spec, const uint8_t *buf, uint32_t num_bytes)
{
    return i2c_write(spec->bus, buf, num_bytes, spec->addr);
}
static inline int i2c_read_dt(const struct i2c_dt_spec *spec, uint8_t *buf, uint32_t num_bytes)
{
    return i2c_read(spec->bus, buf, num_bytes, spec->addr);
}
static inline int i2c_write_read_dt(const struct i2c_dt_spec *spec, const void *write_buf, size_t num_write,
                                    void *read_buf, size_t num_read)
{
    return i2c_write_read(spec->bus, spec->addr, write_buf, num_write, read_buf, num_read);
}
static inline int i2c_burst_read_dt(const struct i2c_dt_spec *spec, uint8_t start_addr, uint8_t *buf,
                                    uint32_t num_bytes)
{
    return i2c_burst_read(spec->bus, spec->addr, start_addr, buf, num_bytes);
}
static inline int i2c_burst_write_dt(const struct i2c_dt_spec *spec, uint8_t start_addr, const uint8_t *buf,
                                     uint32_t num_bytes)
{
    return i2c_burst_write(spec->bus, spec->addr, start_addr, buf, num_bytes);
}
static inline int i2c_reg_read_byte_dt(const struct i2c_dt_spec *spec, uint8_t reg_addr, uint8_t *value)
{
    return i2c_reg_read_byte(spec->bus, spec->addr, reg_addr, value);
}
static inline int i2c_reg_write_byte_dt(const struct i2c_dt_spec *spec, uint8_t reg_addr, uint8_t value)
{
    return i2c_reg_write_byte(spec->bus, spec->addr, reg_addr, value);
}
#endif
