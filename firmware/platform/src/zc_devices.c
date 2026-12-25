/* BL702 backends for the Zephyr compat layer: SYS_INIT registry, GPIO, flash, flash areas. */
#include <stdlib.h>

#include <zephyr/kernel.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/storage/flash_map.h>

#include "bflb_flash.h"
/* bflb_gpio.h redefines GPIO_INPUT/GPIO_OUTPUT with lhal bit values: keep the Zephyr flag values
 * for decoding gpio_flags_t, and let the lhal names win for bflb_gpio_init(). */
enum { ZC_ZFLAG_INPUT = GPIO_INPUT, ZC_ZFLAG_OUTPUT = GPIO_OUTPUT };
#undef GPIO_INPUT
#undef GPIO_OUTPUT
#include "bflb_gpio.h"
#include "bflb_irq.h"
#include "bflb_clock.h"
#include "bflb_pwm_v1.h"
#include <zephyr/drivers/pwm.h>

LOG_MODULE_REGISTER(zc_devices, LOG_LEVEL_INF);

struct zc_nrf_ficr zc_nrf_ficr;
struct zc_nrf_power zc_nrf_power = { .USBREGSTATUS = 1 };
struct zc_nrf_rtc zc_nrf_rtc1;
struct onoff_manager;
struct onoff_manager_impl {
    int refs;
};
struct onoff_manager_impl zc_hf_onoff;

/* ------------------------------------------------------------------ SYS_INIT */
static struct zc_sys_init *zc_init_list;

void zc_register_sys_init(struct zc_sys_init *e)
{
    e->next = zc_init_list;
    zc_init_list = e;
}

void zc_run_sys_init(void)
{
    /* selection-sort style: run in (level, prio, registration) order */
    for (int level = 0; level <= ZC_INIT_LEVEL_SMP; level++) {
        int last_prio = -1;
        for (;;) {
            int best = 1 << 30;
            for (struct zc_sys_init *e = zc_init_list; e; e = e->next) {
                if (e->level == level && e->prio > last_prio && e->prio < best) {
                    best = e->prio;
                }
            }
            if (best == (1 << 30)) {
                break;
            }
            for (struct zc_sys_init *e = zc_init_list; e; e = e->next) {
                if (e->level == level && e->prio == best) {
                    int r = e->fn();
                    if (r) {
                        LOG_WRN("SYS_INIT %s -> %d", e->name, r);
                    }
                }
            }
            last_prio = best;
        }
    }
}

/* ------------------------------------------------------------------ devices */
const struct device zc_gpio_port = { .name = "gpio", .ready = true };
const struct device zc_flash_dev = { .name = "flash", .ready = true };
const struct device __zc_dev_DT_N_NODELABEL_gpio0 = { .name = "gpio0", .ready = true };

const struct device *zc_device_get(const char *node)
{
    (void)node;
    return NULL;
}

const struct device *device_get_binding(const char *name)
{
    (void)name;
    return NULL;
}

/* ------------------------------------------------------------------ GPIO */
static struct bflb_device_s *gpio_dev;
static uint32_t active_low_mask;
static struct gpio_callback *gpio_cbs;
static uint32_t gpio_int_mask;

static struct bflb_device_s *gpio_get(void)
{
    if (!gpio_dev) {
        gpio_dev = bflb_device_get_by_name("gpio");
    }
    return gpio_dev;
}

int zc_gpio_active_low_mask(void)
{
    return (int)active_low_mask;
}

void zc_gpio_set_active_low(gpio_pin_t pin, bool active_low)
{
    if (active_low) {
        active_low_mask |= BIT(pin);
    } else {
        active_low_mask &= ~BIT(pin);
    }
}

int gpio_pin_configure(const struct device *port, gpio_pin_t pin, gpio_flags_t flags)
{
    (void)port;
    struct bflb_device_s *g = gpio_get();
    uint32_t cfg = GPIO_SMT_EN | GPIO_DRV_0;
#if defined(ZC_BOARD_BL702S) && ZC_BL702S_LED_MIRRORED
    if (pin == 1) {
        cfg = GPIO_SMT_EN | GPIO_DRV_3; /* sources the LED's common anode (WIRING.md section 6) */
    }
#endif
    if (flags & GPIO_PULL_UP) {
        cfg |= GPIO_PULLUP;
    } else if (flags & GPIO_PULL_DOWN) {
        cfg |= GPIO_PULLDOWN;
    } else {
        cfg |= GPIO_FLOAT;
    }
    if (flags & ZC_ZFLAG_OUTPUT) {
        bool high;
        if (flags & GPIO_OUTPUT_INIT_LOGICAL) {
            bool active = (flags & GPIO_OUTPUT_INIT_HIGH) != 0;
            high = (active_low_mask & BIT(pin)) ? !active : active;
        } else {
            high = (flags & GPIO_OUTPUT_INIT_HIGH) != 0;
        }
        bflb_gpio_init(g, pin, GPIO_OUTPUT | cfg);
        if (flags & (GPIO_OUTPUT_INIT_HIGH | GPIO_OUTPUT_INIT_LOW)) {
            high ? bflb_gpio_set(g, pin) : bflb_gpio_reset(g, pin);
        }
    } else if (flags & ZC_ZFLAG_INPUT) {
        bflb_gpio_init(g, pin, GPIO_INPUT | cfg);
    } else {
        bflb_gpio_deinit(g, pin);
    }
    return 0;
}

int gpio_pin_get_raw(const struct device *port, gpio_pin_t pin)
{
    (void)port;
    return bflb_gpio_read(gpio_get(), pin) ? 1 : 0;
}

int gpio_pin_set_raw(const struct device *port, gpio_pin_t pin, int value)
{
    (void)port;
#ifdef ZC_BOARD_PCB2
    /* BL702 GPIO writes are whole-port read/modify/write. A preempted LED
     * update must not restore a stale PA enable over the radio ISR's write. */
    unsigned key = irq_lock();
#endif
    value ? bflb_gpio_set(gpio_get(), pin) : bflb_gpio_reset(gpio_get(), pin);
#ifdef ZC_BOARD_PCB2
    irq_unlock(key);
#endif
    return 0;
}

/*
 * PWM on a pad (zephyr/drivers/pwm.h): GPIO n carries PWM channel n % 5. The output is high for the first `pulse`
 * of `period` XCLK counts, or low with PWM_POLARITY_INVERTED; 0 and `period` give a steady level. The first call
 * for a channel sets it up and hands the pad to the PWM block; later calls only move the threshold.
 */
const struct device zc_pwm_dev = { .name = "pwm", .ready = true };

int zc_pwm_set(uint32_t pin, uint32_t period, uint32_t pulse, pwm_flags_t flags)
{
    static uint8_t started;
    struct bflb_device_s *pwm = bflb_device_get_by_name(BFLB_NAME_PWM_V1);
    uint8_t ch = pin % 5;
    if (!pwm || pin > 31 || !period || period > 65535 || pulse > period) {
        return -EINVAL;
    }
    if (!(started & BIT(ch))) {
        struct bflb_pwm_v1_channel_config_s cfg = { .clk_source = BFLB_SYSTEM_XCLK, .clk_div = 1, .period = period };
        bflb_pwm_v1_channel_init(pwm, ch, &cfg);
        bflb_pwm_v1_feature_control(pwm, ch, PWM_CMD_SET_OUT_INVERT, (flags & PWM_POLARITY_INVERTED) != 0);
        bflb_pwm_v1_channel_set_threshold(pwm, ch, 0, pulse);
        bflb_pwm_v1_start(pwm, ch);
        bflb_gpio_init(gpio_get(), pin, GPIO_FUNC_PWM0 | GPIO_ALTERNATE | GPIO_FLOAT | GPIO_SMT_EN | GPIO_DRV_1);
        started |= BIT(ch);
    } else {
        bflb_pwm_v1_channel_set_threshold(pwm, ch, 0, pulse);
    }
    return 0;
}

int gpio_pin_toggle(const struct device *port, gpio_pin_t pin)
{
    (void)port;
    /* output value register of BL702 GLB: read back the pad level */
    return gpio_pin_set_raw(port, pin, !gpio_pin_get_raw(port, pin));
}

/* Pins that asked for both edges. BL702 triggers on one edge only, so each interrupt re-arms the edge away
 * from the level the pad now reads; a change during re-arming is caught by the second read. */
static uint32_t gpio_both_edge_mask;

static void gpio_arm_both_edges(struct bflb_device_s *g, int pin)
{
    for (int i = 0; i < 4; i++) {
        bool level = bflb_gpio_read(g, pin);
        bflb_gpio_int_init(g, pin, level ? GPIO_INT_TRIG_MODE_SYNC_FALLING_EDGE : GPIO_INT_TRIG_MODE_SYNC_RISING_EDGE);
        bflb_gpio_int_clear(g, pin);
        bflb_gpio_int_mask(g, pin, false);
        if ((bool)bflb_gpio_read(g, pin) == level) {
            return;
        }
    }
}

static void gpio_isr(int irq, void *arg)
{
    (void)irq;
    (void)arg;
    struct bflb_device_s *g = gpio_get();
    uint32_t fired = 0;
    for (int pin = 0; pin < 32; pin++) {
        if ((gpio_int_mask & BIT(pin)) && bflb_gpio_get_intstatus(g, pin)) {
            bflb_gpio_int_clear(g, pin);
            if (gpio_both_edge_mask & BIT(pin)) {
                gpio_arm_both_edges(g, pin);
            }
            fired |= BIT(pin);
        }
    }
    for (struct gpio_callback *cb = gpio_cbs; cb && fired; cb = cb->next) {
        if (cb->pin_mask & fired) {
            cb->handler(&zc_gpio_port, cb, cb->pin_mask & fired);
        }
    }
}

int gpio_pin_interrupt_configure(const struct device *port, gpio_pin_t pin, gpio_flags_t flags)
{
    (void)port;
    struct bflb_device_s *g = gpio_get();
    gpio_both_edge_mask &= ~BIT(pin);
    if (flags & GPIO_INT_DISABLE || !(flags & GPIO_INT_ENABLE)) {
        bflb_gpio_int_mask(g, pin, true);
        gpio_int_mask &= ~BIT(pin);
        return 0;
    }
    uint8_t trig;
    bool hi = flags & GPIO_INT_HIGH_1, lo = flags & GPIO_INT_LOW_0;
    if ((flags & GPIO_INT_LEVELS_LOGICAL) && (active_low_mask & BIT(pin))) {
        bool t = hi;
        hi = lo;
        lo = t;
    }
    if (flags & GPIO_INT_EDGE) {
        /* BL702 has no both-edge trigger: use the edge away from the current level, re-armed in gpio_isr */
        if (hi && lo) {
            trig = bflb_gpio_read(g, pin) ? GPIO_INT_TRIG_MODE_SYNC_FALLING_EDGE : GPIO_INT_TRIG_MODE_SYNC_RISING_EDGE;
            gpio_both_edge_mask |= BIT(pin);
        } else {
            trig = hi ? GPIO_INT_TRIG_MODE_SYNC_RISING_EDGE : GPIO_INT_TRIG_MODE_SYNC_FALLING_EDGE;
        }
    } else {
        trig = hi ? GPIO_INT_TRIG_MODE_SYNC_HIGH_LEVEL : GPIO_INT_TRIG_MODE_SYNC_LOW_LEVEL;
    }
    bflb_gpio_int_init(g, pin, trig);
    bflb_gpio_int_clear(g, pin);
    bflb_gpio_int_mask(g, pin, false);
    gpio_int_mask |= BIT(pin);
    static bool attached;
    if (!attached) {
        attached = true;
        bflb_irq_attach(g->irq_num, gpio_isr, NULL);
        bflb_irq_enable(g->irq_num);
    }
    return 0;
}

int gpio_add_callback(const struct device *port, struct gpio_callback *callback)
{
    (void)port;
    callback->next = gpio_cbs;
    gpio_cbs = callback;
    return 0;
}

int gpio_remove_callback(const struct device *port, struct gpio_callback *callback)
{
    (void)port;
    for (struct gpio_callback **p = &gpio_cbs; *p; p = &(*p)->next) {
        if (*p == callback) {
            *p = callback->next;
            return 0;
        }
    }
    return -EINVAL;
}

/* ------------------------------------------------------------------ flash (absolute offsets) */
#define FLASH_PAGE 4096
#define FLASH_SIZE (512 * 1024)
static const struct flash_parameters flash_params = { .write_block_size = 4, .erase_value = 0xff };

static bool flash_range_ok(off_t offset, size_t len)
{
    /* Never touch boot2, partition tables or the running image through the Zephyr API. */
    return offset >= 0x78000 && (size_t)offset + len <= FLASH_SIZE;
}

int flash_read(const struct device *dev, off_t offset, void *data, size_t len)
{
    (void)dev;
    if (offset < 0 || (size_t)offset + len > FLASH_SIZE) {
        return -EINVAL;
    }
    return bflb_flash_read((uint32_t)offset, data, len) == 0 ? 0 : -EIO;
}

int flash_write(const struct device *dev, off_t offset, const void *data, size_t len)
{
    (void)dev;
    if (!flash_range_ok(offset, len)) {
        return -EINVAL;
    }
    return bflb_flash_write((uint32_t)offset, (uint8_t *)data, len) == 0 ? 0 : -EIO;
}

int flash_erase(const struct device *dev, off_t offset, size_t size)
{
    (void)dev;
    if (!flash_range_ok(offset, size) || (offset % FLASH_PAGE) || (size % FLASH_PAGE)) {
        return -EINVAL;
    }
    return bflb_flash_erase((uint32_t)offset, size) == 0 ? 0 : -EIO;
}

int flash_flatten(const struct device *dev, off_t offset, size_t size)
{
    return flash_erase(dev, offset, size);
}

const struct flash_parameters *flash_get_parameters(const struct device *dev)
{
    (void)dev;
    return &flash_params;
}

size_t flash_get_write_block_size(const struct device *dev)
{
    (void)dev;
    return flash_params.write_block_size;
}

int flash_get_page_info_by_offs(const struct device *dev, off_t offset, struct flash_pages_info *info)
{
    (void)dev;
    if (offset < 0 || offset >= FLASH_SIZE) {
        return -EINVAL;
    }
    info->index = (uint32_t)(offset / FLASH_PAGE);
    info->start_offset = (off_t)info->index * FLASH_PAGE;
    info->size = FLASH_PAGE;
    return 0;
}

int flash_get_page_info_by_idx(const struct device *dev, uint32_t page_index, struct flash_pages_info *info)
{
    return flash_get_page_info_by_offs(dev, (off_t)page_index * FLASH_PAGE, info);
}

size_t flash_get_page_count(const struct device *dev)
{
    (void)dev;
    return FLASH_SIZE / FLASH_PAGE;
}

static const struct flash_area zc_areas[] = {
    { .fa_id = ZC_PARTITION_ID_storage_partition, .fa_off = ZC_PARTITION_OFFSET_storage_partition,
      .fa_size = ZC_PARTITION_SIZE_storage_partition, .fa_dev = &zc_flash_dev },
};

int flash_area_open(uint8_t id, const struct flash_area **fa)
{
    for (size_t i = 0; i < ARRAY_SIZE(zc_areas); i++) {
        if (zc_areas[i].fa_id == id) {
            *fa = &zc_areas[i];
            return 0;
        }
    }
    return -ENOENT;
}

int flash_area_read(const struct flash_area *fa, off_t off, void *dst, size_t len)
{
    return flash_read(fa->fa_dev, fa->fa_off + off, dst, len);
}

int flash_area_write(const struct flash_area *fa, off_t off, const void *src, size_t len)
{
    return flash_write(fa->fa_dev, fa->fa_off + off, src, len);
}

int flash_area_erase(const struct flash_area *fa, off_t off, size_t len)
{
    return flash_erase(fa->fa_dev, fa->fa_off + off, len);
}
