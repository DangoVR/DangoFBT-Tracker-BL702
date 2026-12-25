/* BL702S SPI0 with GPIO chip select across segmented IMU register/FIFO reads. */
#include <zephyr/kernel.h>
#include <zephyr/drivers/spi.h>
#include "bflb_gpio.h"
#include "bflb_spi.h"

const struct device __zc_dev_DT_N_NODELABEL_spi0 = { .name = "spi0", .ready = true };
static K_MUTEX_DEFINE(spi_lock);
static struct bflb_device_s *gpio, *spi;
static uint32_t current_frequency;

static int configure(uint32_t frequency)
{
    if (!frequency) return -EINVAL;
    if (!spi) {
        /* Refuse to change pad muxes if SystemInit did not redirect the SF2 pads. */
        if ((getreg32(0x40000088) & 0x3f) != 0x3f) return -EIO;
        gpio = bflb_device_get_by_name("gpio");
        spi = bflb_device_get_by_name("spi0");
        if (!gpio || !spi) {
            spi = NULL;
            return -ENODEV;
        }
        bflb_gpio_set(gpio, 26);
        bflb_gpio_init(gpio, 26, GPIO_OUTPUT | GPIO_PULLUP | GPIO_DRV_1);
        for (int pin = 23; pin <= 25; pin++)
            bflb_gpio_init(gpio, pin, GPIO_FUNC_SPI0 | GPIO_ALTERNATE | GPIO_FLOAT | GPIO_SMT_EN | GPIO_DRV_1);
    }
    if (frequency != current_frequency) {
        struct bflb_spi_config_s cfg = { .freq = frequency, .role = SPI_ROLE_MASTER, .mode = SPI_MODE3,
                                         .data_width = SPI_DATA_WIDTH_8BIT, .bit_order = SPI_BIT_MSB };
        bflb_spi_init(spi, &cfg);
        current_frequency = frequency;
    }
    return 0;
}

struct cursor {
    const struct spi_buf *buf;
    size_t count;
    size_t offset;
};

static size_t remaining(struct cursor *c)
{
    while (c->count && c->offset == c->buf->len) {
        c->buf++;
        c->count--;
        c->offset = 0;
    }
    return c->count ? c->buf->len - c->offset : 0;
}

int spi_transceive_dt(const struct spi_dt_spec *spec, const struct spi_buf_set *tx, const struct spi_buf_set *rx)
{
    if (!spec || spec->bus != &__zc_dev_DT_N_NODELABEL_spi0 ||
        spec->config.operation != (SPI_MODE_CPOL | SPI_MODE_CPHA | SPI_WORD_SET(8))) return -ENOTSUP;
    struct cursor out = { tx ? tx->buffers : NULL, tx ? tx->count : 0 };
    struct cursor in = { rx ? rx->buffers : NULL, rx ? rx->count : 0 };
    k_mutex_lock(&spi_lock, K_FOREVER);
    int err = configure(spec->config.frequency);
    if (!err) {
        bflb_gpio_reset(gpio, 26);
        for (;;) {
            size_t nt = remaining(&out), nr = remaining(&in);
            size_t n = nt && nr ? MIN(nt, nr) : MAX(nt, nr);
            if (!n) break;
            uint8_t *src = nt ? out.buf->buf : NULL, *dst = nr ? in.buf->buf : NULL;
            err = bflb_spi_poll_exchange(spi, src ? src + out.offset : NULL, dst ? dst + in.offset : NULL, n);
            if (err < 0) break;
            if (nt) out.offset += n;
            if (nr) in.offset += n;
        }
        bflb_gpio_set(gpio, 26);
    }
    k_mutex_unlock(&spi_lock);
    return err < 0 ? err : 0;
}
