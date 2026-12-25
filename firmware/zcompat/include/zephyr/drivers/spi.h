/* Subset of the Zephyr SPI API used by the tracker IMU. */
#ifndef ZCOMPAT_DRIVERS_SPI_H_
#define ZCOMPAT_DRIVERS_SPI_H_
#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <zephyr/device.h>

#define SPI_OP_MODE_MASTER 0U
#define SPI_MODE_CPOL BIT(1)
#define SPI_MODE_CPHA BIT(2)
#define SPI_TRANSFER_MSB (0U)
#define SPI_WORD_SET(_word_size_) ((_word_size_) << 5)

struct spi_config {
    uint32_t frequency;
    uint32_t operation;
    uint16_t slave;
};

struct spi_dt_spec {
    const struct device *bus;
    struct spi_config config;
};

struct spi_buf {
    void *buf;
    size_t len;
};

struct spi_buf_set {
    const struct spi_buf *buffers;
    size_t count;
};

#ifdef ZC_BOARD_BL702S
#define SPI_DT_SPEC_GET(node, op, ...) { .bus = DEVICE_DT_GET(DT_BUS(node)), .config = { .operation = (op) } }
static inline bool spi_is_ready_dt(const struct spi_dt_spec *spec) { return device_is_ready(spec->bus); }
int spi_transceive_dt(const struct spi_dt_spec *spec, const struct spi_buf_set *tx, const struct spi_buf_set *rx);
#else
#define SPI_DT_SPEC_GET(node, op, ...) { 0 }

static inline bool spi_is_ready_dt(const struct spi_dt_spec *spec) { return false; }
static inline int spi_transceive_dt(const struct spi_dt_spec *spec, const struct spi_buf_set *tx,
                                    const struct spi_buf_set *rx)
{
    return -ENOTSUP;
}
#endif
static inline int spi_write_dt(const struct spi_dt_spec *spec, const struct spi_buf_set *tx) { return spi_transceive_dt(spec, tx, NULL); }
static inline int spi_read_dt(const struct spi_dt_spec *spec, const struct spi_buf_set *rx) { return spi_transceive_dt(spec, NULL, rx); }
#endif
