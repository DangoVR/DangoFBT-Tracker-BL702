/*
 * Zephyr UART interrupt-driven API over the platform's USB CDC console (one device: the console).
 * The platform calls the registered callback from a task when RX data arrives or TX room appears.
 */
#ifndef ZCOMPAT_DRIVERS_UART_H_
#define ZCOMPAT_DRIVERS_UART_H_
#include <errno.h>
#include <stdint.h>
#include <zephyr/device.h>

enum uart_line_ctrl {
    UART_LINE_CTRL_BAUD_RATE = 1 << 0,
    UART_LINE_CTRL_RTS = 1 << 1,
    UART_LINE_CTRL_DTR = 1 << 2,
    UART_LINE_CTRL_DCD = 1 << 3,
    UART_LINE_CTRL_DSR = 1 << 4,
};
typedef void (*uart_irq_callback_user_data_t)(const struct device *dev, void *user_data);

int uart_poll_in(const struct device *dev, unsigned char *p_char);
void uart_poll_out(const struct device *dev, unsigned char out_char);
int uart_fifo_fill(const struct device *dev, const uint8_t *tx_data, int size);
int uart_fifo_read(const struct device *dev, uint8_t *rx_data, const int size);
void uart_irq_tx_enable(const struct device *dev);
void uart_irq_tx_disable(const struct device *dev);
int uart_irq_tx_ready(const struct device *dev);
int uart_irq_tx_complete(const struct device *dev);
void uart_irq_rx_enable(const struct device *dev);
void uart_irq_rx_disable(const struct device *dev);
int uart_irq_rx_ready(const struct device *dev);
int uart_irq_is_pending(const struct device *dev);
int uart_irq_update(const struct device *dev);
int uart_irq_callback_user_data_set(const struct device *dev, uart_irq_callback_user_data_t cb, void *user_data);
int uart_line_ctrl_get(const struct device *dev, uint32_t ctrl, uint32_t *val);
static inline int uart_line_ctrl_set(const struct device *dev, uint32_t ctrl, uint32_t val) { (void)dev; (void)ctrl; (void)val; return 0; }
#endif
