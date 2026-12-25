/*
 * BL702S manual off. GPIO28 cannot wake HBN or the PDS GPIO selector (0..7).
 * Retain the CPU in PDS3, with BZ and USB down. A timer wakes only this RAM
 * loop. Full boot is deliberately deferred until the BOOT strap is released.
 */
#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <risc-v/e24/clic.h>
#include "bl702_glb.h"
#include "bl702_hbn.h"
#include "bl702_irq.h"
#include "bl702_pds.h"
#include "bflb_adc.h"
#include "bflb_gpio.h"
#include "bflb_wdg.h"
#include "esb.h"
#include "zc_button_off.h"
#include "zc_watchdog.h"

struct usb_endpoint_descriptor;
#include "usb_dc.h"

#define SW0_PIN DT_GPIO_PIN(DT_ALIAS(sw0), gpios)

/* Like the BL702 SDK's pdsCfgLevel3. Keep the configuration in RAM.
 * pm_pds_mode_enter() would float GPIO23..28, restore XIP and clocks and
 * unmask RTOS interrupts on every poll. This is a terminal transition. */
static PDS_DEFAULT_LV_CFG_Type off_pds = {
    .pdsCtl = {
        .pdsStart = 1, .dcdc18Off = 1, .bgSysOff = 1, .gpioIePuPd = 1,
        .puFlash = 1, .clkOff = 1, .memStby = 1, .swPuFlash = 1, .isolation = 1,
        .pdsPwrOff = 1, .socEnbForceOn = 1, .pdsLdoVselEn = 1,
        .pdsRamLowPowerWithClkEn = 1, .ldo11Off = 1,
        .pdsLdoVol = HBN_LDO_LEVEL_1P10V, .pdsCtlRfSel = 2,
    },
    .pdsCtl3 = { .BzIsoEn = 1, .BleIsoEn = 1, .UsbIsoEn = 1 },
    .pdsCtl4 = {
        .cpuMemStby = 1, .cpuGateClk = 1,
        .BzPwrOff = 1, .BzRst = 1, .BzMemStby = 1, .BzGateClk = 1,
        .BlePwrOff = 1, .BleRst = 1, .BleMemStby = 1, .BleGateClk = 1,
        .UsbPwrOff = 1, .UsbRst = 1, .UsbMemStby = 1, .UsbGateClk = 1,
        .MiscMemStby = 1, .MiscGateClk = 1, .MiscAnaPwrOff = 1, .MiscDigPwrOff = 1,
    },
};

static __attribute__((noinline, noreturn)) ATTR_TCM_SECTION void off_loop(void)
{
    struct zc_off_key key = {0};
    HBN_Power_Down_Flash(NULL);
    GLB_Set_System_CLK(GLB_DLL_XTAL_NONE, GLB_SYS_CLK_RC32M);
    AON_Power_Off_XTAL();
    GLB_Power_Off_DLL();
    PDS_Power_Off_PLL();

    uint32_t ticks = ZC_OFF_KEY_TICKS;
    const uint32_t blue = 1u << ZC_LED_BLUE_PIN, green = 1u << ZC_LED_GREEN_PIN;
    /* MIE stays clear. Only the PDS timer can resume WFI and no interrupt
     * handler, clock restore, RTOS tick or flash read runs between sleeps. */
    for (;;) {
        *(volatile uint8_t *)(CLIC_HART0_BASE + CLIC_INTIP_OFFSET + BL702_IRQ_PDS_WAKEUP) = 0;
        PDS_Default_Level_Config(&off_pds, ticks);
        __asm__ volatile("fence\n\twfi" ::: "memory");
        uint32_t flags = BL_RD_REG(PDS_BASE, PDS_INT);
        if (!(flags & (1u << PDS_RO_PDS_WAKEUP_EVENT_POS))) continue;
        bool high = (BL_RD_REG(GLB_BASE, GLB_GPIO_CFGCTL30) & (1u << SW0_PIN)) != 0;
        enum zc_off_action action = zc_off_sample(&key, high);
        /* No PWM or scheduler here. Switch both active-low sinks in a single
         * write, leaving the anode and the other parked outputs alone. */
        uint32_t out = BL_RD_REG(GLB_BASE, GLB_GPIO_CFGCTL32) | blue | green;
        if (action == ZC_OFF_BLUE) out &= ~blue;
        if (action == ZC_OFF_GREEN) out &= ~green;
        BL_WR_REG(GLB_BASE, GLB_GPIO_CFGCTL32, out);
        if (action == ZC_OFF_BOOT) {
            if (!(BL_RD_REG(GLB_BASE, GLB_GPIO_CFGCTL30) & (1u << SW0_PIN))) break;
            key.released = 0;
        }
        ticks = action == ZC_OFF_IDLE ? ZC_OFF_IDLE_TICKS : ZC_OFF_KEY_TICKS;
    }
    __asm__ volatile("fence" ::: "memory");
    GLB_SW_POR_Reset();
    for (;;) {}
}

static void park_output(struct bflb_device_s *gpio, unsigned pin, bool high)
{
    if (high) {
        bflb_gpio_set(gpio, pin);
    } else {
        bflb_gpio_reset(gpio, pin);
    }
    unsigned drive = GPIO_DRV_1;
#ifdef ZC_LED_SOURCE_PIN
    if (pin == ZC_LED_SOURCE_PIN) drive = GPIO_DRV_3;
#endif
    bflb_gpio_init(gpio, pin, GPIO_OUTPUT | GPIO_FLOAT | drive);
}

/* Called only after the power owner has stopped both sensors and saved
 * state. An empty cell always takes the existing charger-only path. */
void zc_button_poweroff(void)
{
    (void)irq_lock();
    zc_lowbatt_poweroff();
    esb_disable();
    usb_dc_deinit(0);
    bflb_adc_deinit(bflb_device_get_by_name("adc"));
    struct bflb_device_s *gpio = bflb_device_get_by_name("gpio");
    park_output(gpio, 15, false); /* battery divider */
    park_output(gpio, 26, true);  /* IMU CS */
    park_output(gpio, 23, true);  /* idle SPI mode 3 */
    park_output(gpio, 24, true);  /* SDI/SDA idle */
    /* No charger pulls or digital input buffers on unused, floating pins. */
    GLB_GPIO_Set_HZ(2);   /* CHG_N */
    GLB_GPIO_Set_HZ(27);  /* ERR_N */
    GLB_GPIO_Set_HZ(25);  /* IMU MISO */
    GLB_GPIO_Set_HZ(9);   /* IMU INT1 */
    park_output(gpio, 0, true);   /* LED sinks high, including GPIO0 with R8 */
    park_output(gpio, 14, true);
    park_output(gpio, 1, true);
    bflb_gpio_init(gpio, SW0_PIN, GPIO_INPUT | GPIO_FLOAT | GPIO_SMT_EN);

    zc_wd_planned_off();
#ifdef ZC_BOOT_GUARD
    bflb_wdg_stop(bflb_device_get_by_name(BFLB_NAME_WDT));
#endif
    /* A normal boot on release, even in a USB boot-guard build. */
    BL_WR_REG(HBN_BASE, HBN_RSV0, 0);
    for (unsigned irq = 0; irq <= BL702_IRQ_WIFI_IPC; ++irq) {
        *(volatile uint8_t *)(CLIC_HART0_BASE + CLIC_INTIE_OFFSET + irq) = 0;
    }
    /* Bit zero in both the PDS source and event fields is the sleep counter. */
    BL_WR_REG(PDS_BASE, PDS_INT, PDS_CR_PDS_RF_DONE_INT_MASK_MSK | PDS_CR_PDS_PLL_DONE_INT_MASK_MSK |
              (1u << PDS_CR_PDS_WAKEUP_SRC_EN_POS));
    *(volatile uint8_t *)(CLIC_HART0_BASE + CLIC_INTIE_OFFSET + BL702_IRQ_PDS_WAKEUP) = 1;
    HBN_Set_Ldo11_All_Vout(HBN_LDO_LEVEL_1P10V);
    HBN_Set_Ldo11rt_Drive_Strength(HBN_LDO11RT_DRIVE_STRENGTH_25_250UA);
    AON_Set_LDO11_SOC_Sstart_Delay(2);
    off_loop();
}
