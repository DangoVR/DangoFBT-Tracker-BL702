/* Zephyr GPIO API subset over bflb_gpio (single port "gpio" with pins 0..31). */
#ifndef ZCOMPAT_DRIVERS_GPIO_H_
#define ZCOMPAT_DRIVERS_GPIO_H_
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/sys/util.h>

typedef uint8_t gpio_pin_t;
typedef uint32_t gpio_flags_t;
typedef uint16_t gpio_dt_flags_t;
typedef uint32_t gpio_port_pins_t;
typedef uint32_t gpio_port_value_t;

#define GPIO_INPUT BIT(16)
#define GPIO_OUTPUT BIT(17)
#define GPIO_DISCONNECTED 0
#define GPIO_OUTPUT_INIT_LOW BIT(18)
#define GPIO_OUTPUT_INIT_HIGH BIT(19)
#define GPIO_OUTPUT_INIT_LOGICAL BIT(20)
#define GPIO_OUTPUT_LOW (GPIO_OUTPUT | GPIO_OUTPUT_INIT_LOW)
#define GPIO_OUTPUT_HIGH (GPIO_OUTPUT | GPIO_OUTPUT_INIT_HIGH)
#define GPIO_OUTPUT_INACTIVE (GPIO_OUTPUT | GPIO_OUTPUT_INIT_LOW | GPIO_OUTPUT_INIT_LOGICAL)
#define GPIO_OUTPUT_ACTIVE (GPIO_OUTPUT | GPIO_OUTPUT_INIT_HIGH | GPIO_OUTPUT_INIT_LOGICAL)
#define GPIO_ACTIVE_HIGH 0
#define GPIO_ACTIVE_LOW BIT(0)
#define GPIO_SINGLE_ENDED BIT(1)
#define GPIO_OPEN_DRAIN (GPIO_SINGLE_ENDED)
#define GPIO_PULL_UP BIT(4)
#define GPIO_PULL_DOWN BIT(5)

#define GPIO_INT_DISABLE BIT(21)
#define GPIO_INT_ENABLE BIT(22)
#define GPIO_INT_LEVELS_LOGICAL BIT(23)
#define GPIO_INT_EDGE BIT(24)
#define GPIO_INT_LOW_0 BIT(25)
#define GPIO_INT_HIGH_1 BIT(26)
#define GPIO_INT_EDGE_RISING (GPIO_INT_ENABLE | GPIO_INT_EDGE | GPIO_INT_HIGH_1)
#define GPIO_INT_EDGE_FALLING (GPIO_INT_ENABLE | GPIO_INT_EDGE | GPIO_INT_LOW_0)
#define GPIO_INT_EDGE_BOTH (GPIO_INT_ENABLE | GPIO_INT_EDGE | GPIO_INT_LOW_0 | GPIO_INT_HIGH_1)
#define GPIO_INT_LEVEL_LOW (GPIO_INT_ENABLE | GPIO_INT_LOW_0)
#define GPIO_INT_LEVEL_HIGH (GPIO_INT_ENABLE | GPIO_INT_HIGH_1)
#define GPIO_INT_EDGE_TO_ACTIVE (GPIO_INT_ENABLE | GPIO_INT_LEVELS_LOGICAL | GPIO_INT_EDGE | GPIO_INT_HIGH_1)
#define GPIO_INT_EDGE_TO_INACTIVE (GPIO_INT_ENABLE | GPIO_INT_LEVELS_LOGICAL | GPIO_INT_EDGE | GPIO_INT_LOW_0)
#define GPIO_INT_LEVEL_ACTIVE (GPIO_INT_ENABLE | GPIO_INT_LEVELS_LOGICAL | GPIO_INT_HIGH_1)
#define GPIO_INT_LEVEL_INACTIVE (GPIO_INT_ENABLE | GPIO_INT_LEVELS_LOGICAL | GPIO_INT_LOW_0)

struct gpio_dt_spec {
    const struct device *port;
    gpio_pin_t pin;
    gpio_dt_flags_t dt_flags;
};

struct gpio_callback;
typedef void (*gpio_callback_handler_t)(const struct device *port, struct gpio_callback *cb, gpio_port_pins_t pins);
struct gpio_callback {
    struct gpio_callback *next;
    gpio_callback_handler_t handler;
    gpio_port_pins_t pin_mask;
};

extern const struct device zc_gpio_port;

/* GPIO_DT_SPEC_GET: ZC_DT_GPIO_PIN_/FLAGS_<node>__<prop>_<idx> from the board's zc_devicetree.h */
#define GPIO_DT_SPEC_GET_BY_IDX(node, prop, idx)                                                                  \
    { .port = &zc_gpio_port, .pin = DT_GPIO_PIN_BY_IDX(node, prop, idx), .dt_flags = DT_GPIO_FLAGS_BY_IDX(node, prop, idx) }
#define GPIO_DT_SPEC_GET(node, prop) GPIO_DT_SPEC_GET_BY_IDX(node, prop, 0)
#define GPIO_DT_SPEC_GET_BY_IDX_OR(node, prop, idx, def)                                                          \
    COND_CODE_1(DT_NODE_HAS_PROP(node, prop), (GPIO_DT_SPEC_GET_BY_IDX(node, prop, idx)), (def))
#define GPIO_DT_SPEC_GET_OR(node, prop, def) GPIO_DT_SPEC_GET_BY_IDX_OR(node, prop, 0, def)

int gpio_pin_configure(const struct device *port, gpio_pin_t pin, gpio_flags_t flags);
int gpio_pin_get_raw(const struct device *port, gpio_pin_t pin);
int gpio_pin_set_raw(const struct device *port, gpio_pin_t pin, int value);
int gpio_pin_toggle(const struct device *port, gpio_pin_t pin);
int gpio_pin_interrupt_configure(const struct device *port, gpio_pin_t pin, gpio_flags_t flags);
int gpio_add_callback(const struct device *port, struct gpio_callback *callback);
int gpio_remove_callback(const struct device *port, struct gpio_callback *callback);
int zc_gpio_active_low_mask(void);
void zc_gpio_set_active_low(gpio_pin_t pin, bool active_low);

static inline int gpio_pin_get(const struct device *port, gpio_pin_t pin)
{
    int v = gpio_pin_get_raw(port, pin);
    return (zc_gpio_active_low_mask() & BIT(pin)) ? !v : v;
}
static inline int gpio_pin_set(const struct device *port, gpio_pin_t pin, int value)
{
    return gpio_pin_set_raw(port, pin, (zc_gpio_active_low_mask() & BIT(pin)) ? !value : !!value);
}
static inline void gpio_init_callback(struct gpio_callback *cb, gpio_callback_handler_t handler, gpio_port_pins_t pin_mask)
{
    cb->handler = handler;
    cb->pin_mask = pin_mask;
}
static inline bool gpio_is_ready_dt(const struct gpio_dt_spec *spec) { return device_is_ready(spec->port); }
static inline int gpio_pin_configure_dt(const struct gpio_dt_spec *spec, gpio_flags_t extra)
{
    zc_gpio_set_active_low(spec->pin, spec->dt_flags & GPIO_ACTIVE_LOW);
    return gpio_pin_configure(spec->port, spec->pin, extra | spec->dt_flags);
}
static inline int gpio_pin_get_dt(const struct gpio_dt_spec *spec) { return gpio_pin_get(spec->port, spec->pin); }
static inline int gpio_pin_set_dt(const struct gpio_dt_spec *spec, int value) { return gpio_pin_set(spec->port, spec->pin, value); }
static inline int gpio_pin_toggle_dt(const struct gpio_dt_spec *spec) { return gpio_pin_toggle(spec->port, spec->pin); }
static inline int gpio_pin_interrupt_configure_dt(const struct gpio_dt_spec *spec, gpio_flags_t flags)
{
    return gpio_pin_interrupt_configure(spec->port, spec->pin, flags);
}

#endif
