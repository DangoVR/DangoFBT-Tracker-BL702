/*
 * nRF GPIO HAL subset used by the fork, mapped onto BL702 GPIO (single port: absolute pin = GPIO n).
 * SENSE (system-off wake) has no BL702 equivalent wired up: it is accepted and ignored.
 */
#ifndef ZC_HAL_NRF_GPIO_H_
#define ZC_HAL_NRF_GPIO_H_
#include <stdbool.h>
#include <stdint.h>
#include <zephyr/drivers/gpio.h>

typedef enum { NRF_GPIO_PIN_DIR_INPUT = 0, NRF_GPIO_PIN_DIR_OUTPUT = 1 } nrf_gpio_pin_dir_t;
typedef enum { NRF_GPIO_PIN_INPUT_CONNECT = 0, NRF_GPIO_PIN_INPUT_DISCONNECT = 1 } nrf_gpio_pin_input_t;
typedef enum { NRF_GPIO_PIN_NOPULL = 0, NRF_GPIO_PIN_PULLDOWN = 1, NRF_GPIO_PIN_PULLUP = 3 } nrf_gpio_pin_pull_t;
typedef enum { NRF_GPIO_PIN_S0S1 = 0, NRF_GPIO_PIN_H0H1 = 3 } nrf_gpio_pin_drive_t;
typedef enum { NRF_GPIO_PIN_NOSENSE = 0, NRF_GPIO_PIN_SENSE_HIGH = 2, NRF_GPIO_PIN_SENSE_LOW = 3 } nrf_gpio_pin_sense_t;

#define NRF_GPIO_PIN_MAP(port, pin) (((port) << 5) | ((pin) & 0x1F))
#define NRF_DT_GPIOS_TO_PSEL(node, prop) DT_GPIO_PIN(node, prop)
#define NRF_DT_GPIOS_TO_PSEL_BY_IDX(node, prop, idx) DT_GPIO_PIN_BY_IDX(node, prop, idx)

static inline gpio_flags_t zc_nrf_pull_flags(nrf_gpio_pin_pull_t pull)
{
    return pull == NRF_GPIO_PIN_PULLUP ? GPIO_PULL_UP : pull == NRF_GPIO_PIN_PULLDOWN ? GPIO_PULL_DOWN : 0;
}

static inline void nrf_gpio_cfg(uint32_t pin, nrf_gpio_pin_dir_t dir, nrf_gpio_pin_input_t input,
                                nrf_gpio_pin_pull_t pull, nrf_gpio_pin_drive_t drive, nrf_gpio_pin_sense_t sense)
{
    (void)drive;
    (void)sense;
    gpio_flags_t f = zc_nrf_pull_flags(pull);
    if (dir == NRF_GPIO_PIN_DIR_OUTPUT) {
        f |= GPIO_OUTPUT;
    } else if (input == NRF_GPIO_PIN_INPUT_CONNECT) {
        f |= GPIO_INPUT;
    }
    gpio_pin_configure(&zc_gpio_port, (gpio_pin_t)pin, f);
}
static inline void nrf_gpio_cfg_input(uint32_t pin, nrf_gpio_pin_pull_t pull)
{
    nrf_gpio_cfg(pin, NRF_GPIO_PIN_DIR_INPUT, NRF_GPIO_PIN_INPUT_CONNECT, pull, NRF_GPIO_PIN_S0S1, NRF_GPIO_PIN_NOSENSE);
}
static inline void nrf_gpio_cfg_output(uint32_t pin)
{
    nrf_gpio_cfg(pin, NRF_GPIO_PIN_DIR_OUTPUT, NRF_GPIO_PIN_INPUT_DISCONNECT, NRF_GPIO_PIN_NOPULL, NRF_GPIO_PIN_S0S1,
                 NRF_GPIO_PIN_NOSENSE);
}
static inline void nrf_gpio_cfg_default(uint32_t pin)
{
    gpio_pin_configure(&zc_gpio_port, (gpio_pin_t)pin, GPIO_DISCONNECTED);
}
static inline void nrf_gpio_cfg_sense_set(uint32_t pin, nrf_gpio_pin_sense_t sense)
{
    (void)pin;
    (void)sense;
}
static inline void nrf_gpio_pin_clear(uint32_t pin) { gpio_pin_set_raw(&zc_gpio_port, (gpio_pin_t)pin, 0); }
static inline void nrf_gpio_pin_set(uint32_t pin) { gpio_pin_set_raw(&zc_gpio_port, (gpio_pin_t)pin, 1); }
static inline uint32_t nrf_gpio_pin_input_get(uint32_t pin) { return (uint32_t)gpio_pin_get_raw(&zc_gpio_port, (gpio_pin_t)pin); }
static inline void nrf_gpio_pin_latch_clear(uint32_t pin) { (void)pin; }
static inline nrf_gpio_pin_dir_t nrf_gpio_pin_dir_get(uint32_t pin)
{
    (void)pin;
    return NRF_GPIO_PIN_DIR_INPUT;
}
static inline nrf_gpio_pin_pull_t nrf_gpio_pin_pull_get(uint32_t pin)
{
    (void)pin;
    return NRF_GPIO_PIN_NOPULL;
}
#endif
