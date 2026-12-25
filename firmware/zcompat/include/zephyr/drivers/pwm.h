#ifndef ZCOMPAT_DRIVERS_PWM_H_
#define ZCOMPAT_DRIVERS_PWM_H_
#include <errno.h>
#include <stdint.h>
#include <zephyr/device.h>
typedef uint32_t pwm_flags_t;
struct pwm_dt_spec {
    const struct device *dev;
    uint32_t channel;
    uint32_t period;
    pwm_flags_t flags;
};
#define PWM_POLARITY_NORMAL 0
#define PWM_POLARITY_INVERTED 1
#define PWM_USEC(x) ((x)*1000UL)
#define PWM_MSEC(x) (PWM_USEC(x) * 1000UL)
#define PWM_DT_SPEC_GET(node) PWM_DT_SPEC_GET_BY_IDX(node, 0)
/*
 * BL702: a `pwms` entry is a pad, ZC_DT_PWM_PIN_<node>__pwms_<idx> (flags in ZC_DT_PWM_FLAGS_...). GPIO n is
 * wired to PWM channel n % 5. Period and pulse are counts of the 32 MHz XCLK, not nanoseconds: every caller
 * only scales a pulse against the period it reads back from the spec.
 */
#define ZC_PWM_PERIOD 16000u /* 2 kHz */
extern const struct device zc_pwm_dev;
int zc_pwm_set(uint32_t pin, uint32_t period, uint32_t pulse, pwm_flags_t flags);
#define PWM_DT_SPEC_GET_BY_IDX(node, idx)                                                                         \
    COND_CODE_1(DT_NODE_HAS_PROP(node, pwms),                                                                     \
                ({ .dev = &zc_pwm_dev, .channel = Z_DT_NPI(ZC_DT_PWM_PIN_, node, pwms, idx),                      \
                   .period = ZC_PWM_PERIOD, .flags = Z_DT_NPI(ZC_DT_PWM_FLAGS_, node, pwms, idx) }),              \
                ({ 0 }))
static inline bool pwm_is_ready_dt(const struct pwm_dt_spec *spec) { return device_is_ready(spec->dev); }
static inline int pwm_set_dt(const struct pwm_dt_spec *spec, uint32_t period, uint32_t pulse)
{
    return device_is_ready(spec->dev) ? zc_pwm_set(spec->channel, period, pulse, spec->flags) : -ENOTSUP;
}
static inline int pwm_set_pulse_dt(const struct pwm_dt_spec *spec, uint32_t pulse)
{
    return pwm_set_dt(spec, spec->period, pulse);
}
#endif
