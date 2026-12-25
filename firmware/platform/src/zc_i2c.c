/*
 * Zephyr I2C API on the BL702 I2C0 controller (bflb_i2c, polled, 400 kHz).
 * The controller sends <= 4 register-address bytes before a read and moves <= 256 data bytes per
 * transaction. Longer reads repeat the same register address, which is right for FIFO data
 * registers (the only >256-byte reads the fork makes).
 *
 * The RX FIFO holds 8 bytes and overflows (FER) instead of stretching SCL, so a polled read longer
 * than 8 bytes fails whenever the caller is preempted or an ISR runs for more than ~180 us (the
 * radio does). The I2C RX DMA request never fires on BL702 (software DMA requests do move the
 * data), so drivers that need reliable reads must keep each read at <= ZC_I2C_SAFE_READ bytes.
 */
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/drivers/i2c.h>

#include "bflb_gpio.h"
#include "bflb_i2c.h"

#define I2C_MAX_CHUNK 256

const struct device __zc_dev_DT_N_NODELABEL_i2c0 = { .name = "i2c0", .ready = DT_NODE_HAS_STATUS_OKAY(DT_NODELABEL(i2c0)) };

static struct bflb_device_s *i2c0;
static K_MUTEX_DEFINE(i2c_lock);

static struct bflb_device_s *bus(void)
{
#ifdef ZC_I2C0_SCL_PIN
    if (!i2c0) {
        struct bflb_device_s *gpio = bflb_device_get_by_name("gpio");
        bflb_gpio_init(gpio, ZC_I2C0_SCL_PIN, GPIO_FUNC_I2C0 | GPIO_ALTERNATE | GPIO_PULLUP | GPIO_SMT_EN | GPIO_DRV_1);
        bflb_gpio_init(gpio, ZC_I2C0_SDA_PIN, GPIO_FUNC_I2C0 | GPIO_ALTERNATE | GPIO_PULLUP | GPIO_SMT_EN | GPIO_DRV_1);
        i2c0 = bflb_device_get_by_name("i2c0");
        bflb_i2c_init(i2c0, 400000);
    }
#endif
    return i2c0;
}

int i2c_configure(const struct device *dev, uint32_t dev_config)
{
    (void)dev;
    (void)dev_config;
    return bus() ? 0 : -ENODEV;
}

/* BL702-PORT-DEBUG (temporary) */
struct i2c_dbg { int err; uint8_t reg; uint16_t len; bool read; uint32_t int_sts, fifo1; };
static struct i2c_dbg i2c_dbg_first, i2c_dbg_last;
static uint32_t i2c_dbg_xfers, i2c_dbg_errs;
void zc_i2c_dump(void)
{
    printk("  i2c xfers %u errs %u | first err %d reg %02x len %u rd %d ints %08x fifo %08x | last err %d reg %02x len %u rd %d ints %08x fifo %08x\n",
           (unsigned)i2c_dbg_xfers, (unsigned)i2c_dbg_errs, i2c_dbg_first.err, i2c_dbg_first.reg, i2c_dbg_first.len,
           i2c_dbg_first.read, (unsigned)i2c_dbg_first.int_sts, (unsigned)i2c_dbg_first.fifo1, i2c_dbg_last.err,
           i2c_dbg_last.reg, i2c_dbg_last.len, i2c_dbg_last.read, (unsigned)i2c_dbg_last.int_sts,
           (unsigned)i2c_dbg_last.fifo1);
}

static int xfer(uint16_t addr, const uint8_t *sub, size_t sub_len, uint8_t *data, size_t len, bool read)
{
    struct bflb_i2c_msg_s msgs[2];
    int n = 0;
    if (sub_len) {
        msgs[n++] = (struct bflb_i2c_msg_s){ .addr = addr, .flags = I2C_M_NOSTOP, .buffer = (uint8_t *)sub,
                                             .length = (uint16_t)sub_len };
    }
    msgs[n++] = (struct bflb_i2c_msg_s){ .addr = addr, .flags = read ? I2C_M_READ : I2C_M_WRITE, .buffer = data,
                                         .length = (uint16_t)len };
    struct bflb_device_s *dev = bus();
    if (!dev) return -ENODEV;
    int r = bflb_i2c_transfer(dev, msgs, n);
    i2c_dbg_xfers++;
    if (r < 0) {
        i2c_dbg_errs++;
        i2c_dbg_last = (struct i2c_dbg){ r, sub_len ? sub[0] : 0xff, (uint16_t)len, read,
                                         *(volatile uint32_t *)(0x4000A300 + 0x04), *(volatile uint32_t *)(0x4000A300 + 0x84) };
        if (!i2c_dbg_first.err) {
            i2c_dbg_first = i2c_dbg_last;
        }
    }
    return r < 0 ? -EIO : 0;
}

int i2c_write_read(const struct device *dev, uint16_t addr, const void *write_buf, size_t num_write, void *read_buf,
                   size_t num_read)
{
    (void)dev;
    if (num_write > 4) {
        return -ENOTSUP;
    }
    int r = 0;
    k_mutex_lock(&i2c_lock, K_FOREVER);
    if (num_read == 0) {
        r = xfer(addr, NULL, 0, (uint8_t *)write_buf, num_write, false);
    }
    for (size_t off = 0; off < num_read && !r; off += I2C_MAX_CHUNK) {
        size_t n = num_read - off > I2C_MAX_CHUNK ? I2C_MAX_CHUNK : num_read - off;
        r = xfer(addr, write_buf, num_write, (uint8_t *)read_buf + off, n, true);
    }
    k_mutex_unlock(&i2c_lock);
    return r;
}

int i2c_write(const struct device *dev, const uint8_t *buf, uint32_t num_bytes, uint16_t addr)
{
    (void)dev;
    if (num_bytes == 0 || num_bytes > I2C_MAX_CHUNK + 4) {
        return -EINVAL;
    }
    k_mutex_lock(&i2c_lock, K_FOREVER);
    /* register-style writes: first byte as sub-address keeps the payload in one transaction */
    int r = num_bytes > 1 ? xfer(addr, buf, 1, (uint8_t *)buf + 1, num_bytes - 1, false)
                          : xfer(addr, NULL, 0, (uint8_t *)buf, 1, false);
    k_mutex_unlock(&i2c_lock);
    return r;
}

int i2c_read(const struct device *dev, uint8_t *buf, uint32_t num_bytes, uint16_t addr)
{
    (void)dev;
    int r = 0;
    k_mutex_lock(&i2c_lock, K_FOREVER);
    for (uint32_t off = 0; off < num_bytes && !r; off += I2C_MAX_CHUNK) {
        uint32_t n = num_bytes - off > I2C_MAX_CHUNK ? I2C_MAX_CHUNK : num_bytes - off;
        r = xfer(addr, NULL, 0, buf + off, n, true);
    }
    k_mutex_unlock(&i2c_lock);
    return r;
}

int i2c_burst_write(const struct device *dev, uint16_t dev_addr, uint8_t start_addr, const uint8_t *buf,
                    uint32_t num_bytes)
{
    (void)dev;
    if (num_bytes > I2C_MAX_CHUNK) {
        return -EINVAL;
    }
    k_mutex_lock(&i2c_lock, K_FOREVER);
    int r = xfer(dev_addr, &start_addr, 1, (uint8_t *)buf, num_bytes, false);
    k_mutex_unlock(&i2c_lock);
    return r;
}

int i2c_transfer(const struct device *dev, struct i2c_msg *msgs, uint8_t num_msgs, uint16_t addr)
{
    /* write(+read) pairs, which is all the fork's interface layer issues */
    if (num_msgs == 1) {
        return (msgs[0].flags & I2C_MSG_READ) ? i2c_read(dev, msgs[0].buf, msgs[0].len, addr)
                                              : i2c_write(dev, msgs[0].buf, msgs[0].len, addr);
    }
    if (num_msgs == 2 && !(msgs[0].flags & I2C_MSG_READ) && (msgs[1].flags & I2C_MSG_READ)) {
        return i2c_write_read(dev, addr, msgs[0].buf, msgs[0].len, msgs[1].buf, msgs[1].len);
    }
    return -ENOTSUP;
}
