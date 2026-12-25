/*
 * Fork system/battery.h on the M0sense: no battery, divider or charger IC; the board runs from USB VBUS.
 * Report VIN as a > 4.3 V reading (the fork's "separate detection of vin" path), so it treats the
 * tracker as plugged with a full supply instead of a dead or abnormal battery.
 */
#include <errno.h>
#include <stddef.h>

#include "system/battery.h"

#ifdef ZC_BOARD_BL702S
#include <zephyr/kernel.h>
#include "bflb_adc.h"
#include "bflb_gpio.h"

/* VBAT_SENSE (GPIO17) on R20 47k from the switched VBAT and R21 33k to GND (WIRING.md section 5). After a
 * power-on reset the chip's always-on pad pull (HBN_REG_EN_HW_PU_PD) puts about 23 kOhm from this pin to the 2V8
 * rail; zc_main.c switches it off at every boot, which leaves the plain divider. A reading takes two samples: the
 * rail through the ADC's internal VDD/2 channel, which corrects the ADC gain (it read 1.47 V for 1.40 V), and the
 * node with the divider on.
 * NOT yet fitted to a scope with the pull off: R_TOP and R_BOTTOM are the schematic values. On USB with the
 * charge complete (4.2 V termination) trackers 1 and 3 read 4.15 and 4.11 V (2026-12-05), so the reading may be
 * 1 to 2 % low. The fit made with the pull on (R_BOTTOM 36 and a third sample with the divider off, 44 mV rms
 * against a scope on the cells of trackers 1 and 3, 2026-12-04) does not carry over.
 * With the divider off the node reads 20 to 40 mV on a board with a cell and 0 on one without (leakage from the
 * cell side), so nothing is subtracted for it.
 * Below about 3.05 V at the cell the regulator drops out, the rail sags with the cell and the reading stops
 * falling. */
#define RAIL_MV 2800
#define R_TOP 47
#define R_BOTTOM 33
static struct bflb_device_s *adc;
static int last_rail, last_on, last_mv = -1;

void zc_battery_dump(void)
{
    printk("  battery %d mV | rail/2 %d on %d mV (ADC) | VBAT = on * %d/%d, rail = %d mV\n", last_mv, last_rail, last_on,
           R_TOP + R_BOTTOM, R_BOTTOM, RAIL_MV);
}

int battery_measure_enable(bool enable)
{
    struct bflb_device_s *gpio = bflb_device_get_by_name("gpio");
    if (!gpio) return -ENODEV;
    if (!enable) {
        bflb_gpio_reset(gpio, 15);
        return 0;
    }
    if (!adc) {
        adc = bflb_device_get_by_name("adc");
        if (!adc) return -ENODEV;
        bflb_gpio_init(gpio, 17, GPIO_ANALOG | GPIO_DRV_0);
        struct bflb_adc_config_s cfg = { .clk_div = ADC_CLK_DIV_32, .continuous_conv_mode = true,
                                         .resolution = ADC_RESOLUTION_16B, .vref = ADC_VREF_3P2V };
        bflb_adc_init(adc, &cfg);
    }
    bflb_gpio_set(gpio, 15);
    return 0;
}

/* One channel, the sixth of six conversions, in mV as the ADC reports it. */
static int adc_mv(int chan)
{
    struct bflb_adc_channel_s c = { .pos_chan = chan, .neg_chan = ADC_CHANNEL_GND };
    int err = bflb_adc_channel_config(adc, &c, 1);
    if (err) return err;
    bflb_adc_feature_control(adc, ADC_CMD_CLR_FIFO, 0);
    bflb_adc_start_conversion(adc);
    uint64_t start = bflb_mtimer_get_time_ms();
    int ret = -ETIMEDOUT;
    for (int i = 0; i < 6; i++) {
        while (!bflb_adc_get_count(adc)) {
            if (bflb_mtimer_get_time_ms() - start > 20) goto done;
        }
        uint32_t raw = bflb_adc_read_raw(adc);
        if (i == 5) {
            struct bflb_adc_result_s result;
            bflb_adc_parse_result(adc, &raw, &result, 1);
            ret = result.millivolt;
        }
    }
done:
    bflb_adc_stop_conversion(adc);
    return ret;
}

/* The divider (GPIO15) is off again on return. */
int battery_sample(void)
{
    int err = battery_measure_enable(true); /* sets up the ADC on first use */
    if (err) return err;
    bflb_adc_vbat_enable(adc);
    int half = adc_mv(ADC_CHANNEL_VABT_HALF);
    bflb_adc_vbat_disable(adc);
    k_msleep(20); /* source 19.4 kOhm into C28 100 nF: tau about 2 ms */
    int on = adc_mv(ADC_CHANNEL_2);
    battery_measure_enable(false);
    if (half < 0 || on < 0) return half < 0 ? half : on;
    last_rail = half;
    last_on = on;
    if (half < 1000) return -EIO;
    /* in rail units: the ADC's gain error cancels */
    last_mv = (int)((int64_t)(R_TOP + R_BOTTOM) * on * RAIL_MV / ((int64_t)R_BOTTOM * 2 * half));
    /* No cell fitted: the node stays at 0. Report no data, the fork's no-battery path, not an error: an error
     * reading at boot raises the system error (fault LED) for good. No cell this board runs on is below 2.5 V. */
    return last_mv < 2500 ? -ENODATA : last_mv;
}

#else
#define ZC_VIN_MV 5000

int battery_measure_enable(bool enable)
{
    (void)enable;
    return 0;
}

int battery_sample(void)
{
    return ZC_VIN_MV;
}

#endif

int battery_charger_state(bool *plugged, bool *charging, bool *charged)
{
    (void)plugged;
    (void)charging;
    (void)charged;
    return -ENOTSUP; /* no charger: the fork falls back to its GPIO/VBUS logic */
}

int battery_charger_snapshot(bool *plugged, bool *charging, bool *charged)
{
    (void)plugged;
    (void)charging;
    (void)charged;
    return -ENOTSUP;
}

/* verbatim from the fork's battery.c */
unsigned int battery_level_pptt(unsigned int batt_mV, const struct battery_level_point *curve)
{
    const struct battery_level_point *pb = curve;

    if (batt_mV >= pb->lvl_mV) {
        return pb->lvl_pptt;
    }
    while ((pb->lvl_pptt > 0) && (batt_mV < pb->lvl_mV)) {
        ++pb;
    }
    if (batt_mV < pb->lvl_mV) {
        return pb->lvl_pptt;
    }
    const struct battery_level_point *pa = pb - 1;
    return pb->lvl_pptt + ((pa->lvl_pptt - pb->lvl_pptt) * (batt_mV - pb->lvl_mV) / (pa->lvl_mV - pb->lvl_mV));
}

int read_batt_mV(int *out)
{
#ifdef ZC_BOARD_BL702S
    int mv = battery_sample();
    if (out) *out = mv;
    static const struct battery_level_point levels[] = {
        {10000, 4150}, {9500, 4025}, {3000, 3650}, {500, 3400}, {0, 3200}
    };
    return mv < 0 ? mv : (int)battery_level_pptt(mv, levels);
#else
    if (out != NULL) {
        *out = ZC_VIN_MV;
    }
    return 10000; /* pptt */
#endif
}
