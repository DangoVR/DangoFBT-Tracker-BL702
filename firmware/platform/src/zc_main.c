/*
 * BL702 entry for the ported fork firmware. Zephyr's boot order is reproduced in a start task:
 * radio init (RF calibration needs a running scheduler) -> system work queue -> SYS_INIT levels ->
 * USB -> static threads (K_THREAD_DEFINE) -> the fork's main() at Zephyr main-thread priority.
 */
#include <zephyr/kernel.h>

#include "bflb_efuse.h"
#include "bflb_gpio.h"
#include "bflb_mtimer.h"
#include "bflb_rtc.h"
#include "bflb_wdg.h"
#include "bl702_glb.h"
#include "bl702_hbn.h"
#include "bl702_pm.h"
#include "board.h"
#include "zc_uf2_entry.h"
#include "zc_watchdog.h"
#include "thread_priority.h"
#ifdef ZC_BOARD_PCB2
#include "pcb2_gpio.h"
#endif

#define APP_MARK(v) (*(volatile uint32_t *)0x4000F10C = 0xA3000000u | (v))

extern int zc_app_main(void);
extern void zc_console_run(void);
extern int esb_bl702_radio_init(void);
extern void zc_sys_work_q_start(void);
extern void zc_usb_init(void);

/*
 * Boot guard (dev builds, ZC_BOOT_GUARD): a build that never enumerates on USB, or that later starves
 * the USB task, must stay recoverable without anyone touching the board. At boot HBN_RSV0 is set to
 * "USB" + 25 s (boot2 then opens its UF2 drive for 25 s on the next reset and clears the flag) and the
 * hardware watchdog is armed for 30 s in reset mode. Only the CDC task feeds it, and only after USB has
 * been configured once. boot2 hands over with its own 30 s watchdog running and re-inits it at boot.
 * Cost: every non-power-on reset waits up to 25 s in boot2. Trackers without a USB host would be reset
 * through boot2 every 30 s, so this is for USB-powered bring-up only.
 */
#define ZC_HBN_RSV0 (*(volatile uint32_t *)0x4000F100)
#ifdef ZC_BOOT_GUARD
static struct bflb_device_s *guard_wdg;
static bool guard_fed_once;

static void zc_boot_guard_arm(void)
{
    struct bflb_wdg_config_s cfg = {
        .clock_source = WDG_CLKSRC_32K,
        .clock_div = 31,      /* 32768 / 32 = 1024 Hz */
        .comp_val = 30 * 1024, /* 30 s */
        .mode = WDG_MODE_RESET,
    };
    ZC_HBN_RSV0 = ZC_BOOT2_USB(25);
    __asm volatile("fence" ::: "memory");
    guard_wdg = bflb_device_get_by_name(BFLB_NAME_WDT);
    bflb_wdg_stop(guard_wdg);
    bflb_wdg_init(guard_wdg, &cfg);
    bflb_wdg_reset_countervalue(guard_wdg);
    bflb_wdg_start(guard_wdg);
}

/* Called from the CDC task loop. */
void zc_boot_guard_feed(bool usb_configured)
{
    if (!guard_wdg) {
        return;
    }
    if (!guard_fed_once) {
        if (!usb_configured) {
            return;
        }
        guard_fed_once = true;
    }
    bflb_wdg_reset_countervalue(guard_wdg);
}
#else
void zc_boot_guard_feed(bool usb_configured)
{
    (void)usb_configured;
}
#endif

#if defined(ZC_BOOT_GUARD_SELFTEST) && ZC_BOOT_GUARD_SELFTEST == 2
/* selftest 2: after USB is up, starve every task (CDC included) 40 s after boot */
static void guard_selftest_hog(void *arg)
{
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(40000));
    printk("BOOT GUARD SELFTEST 2: hogging the CPU now\n");
    vTaskDelay(pdMS_TO_TICKS(200));
    for (;;) {
    }
}
static StaticTask_t hog_tcb;
static StackType_t hog_stack[256];
#endif

#ifdef ZC_FLASH_72M
/*
 * XIP flash clock: the boot header leaves it on XCLK (32 MHz). Instruction-cache refills dominate the
 * fork's XIP code (send path ~5 ms CPU per packet), so run the flash at 72 MHz with one read-sample
 * delay cycle, the SDK's own fast setting (bl702_pm.c PDS_Update_Flash_Ctrl_Setting). Runs from ITCM
 * with interrupts masked: the flash clock is briefly off and every handler lives in XIP.
 */
#include "bl702_glb.h"
extern void bflb_sf_ctrl_set_clock_delay(uint8_t delay);
static void __attribute__((section(".tcm_code.zc_flash_clk"), noinline)) zc_flash_clock_72m(void)
{
    unsigned long m;
    __asm volatile("csrrci %0, mstatus, 8" : "=r"(m)::"memory");
    GLB_Set_SF_CLK(1, GLB_SFLASH_CLK_72M, 0);
    bflb_sf_ctrl_set_clock_delay(1);
    __asm volatile("fence.i" ::: "memory");
    __asm volatile("csrs mstatus, %0" ::"r"(m & 8) : "memory");
}
#endif

static StaticTask_t start_tcb;
/* Allow for the start_task frame while the console runs on this stack. */
static StackType_t start_stack[(CONFIG_MAIN_STACK_SIZE + ZC_STACK_EXTRA + 128) / sizeof(StackType_t)];

static void fill_ficr(void)
{
    uint8_t id[8];
    bflb_efuse_get_chipid(id);
    /* 48-bit device address the fork reads from FICR (pairing address / ESB base) */
    zc_nrf_ficr.DEVICEADDR[0] = ((uint32_t)id[2] << 24) | ((uint32_t)id[3] << 16) | ((uint32_t)id[4] << 8) | id[5];
    zc_nrf_ficr.DEVICEADDR[1] = 0xC000u | ((uint32_t)id[0] << 8) | id[1];
    zc_nrf_ficr.DEVICEID[0] = zc_nrf_ficr.DEVICEADDR[0];
    zc_nrf_ficr.DEVICEID[1] = ((uint32_t)id[6] << 24) | ((uint32_t)id[7] << 16) | ((uint32_t)id[0] << 8) | id[1];
}

static void start_task(void *arg)
{
    (void)arg;
    vTaskSetThreadLocalStoragePointer(NULL, 0, NULL);
    APP_MARK(0x10);
#if defined(ZC_BOARD_PCB2) && ZC_WATCHDOG && !defined(ZC_BOOT_GUARD)
    /* RF calibration runs in IRQ 3. If it never completes, even USB tasks
     * cannot run. Let the existing watchdog reset into a timed UF2 window.
     * Restore the previous boot flag on success, before starting USB. */
    uint32_t saved_boot_flag = ZC_HBN_RSV0;
    ZC_HBN_RSV0 = ZC_BOOT2_USB(25);
    __asm volatile("fence" ::: "memory");
#endif
    esb_bl702_radio_init();
#if defined(ZC_BOARD_PCB2) && ZC_WATCHDOG && !defined(ZC_BOOT_GUARD)
    ZC_HBN_RSV0 = saved_boot_flag;
    __asm volatile("fence" ::: "memory");
#endif
    APP_MARK(0x11);
    zc_sys_work_q_start();
    zc_run_sys_init();
    APP_MARK(0x12);
#if defined(ZC_BOOT_GUARD_SELFTEST) && ZC_BOOT_GUARD_SELFTEST == 1
    /* selftest 1: hang before USB comes up (the failure seen with the spin-only k_sleep) */
    APP_MARK(0x51);
    for (;;) {
    }
#endif
    zc_usb_init();
#if defined(ZC_BOOT_GUARD_SELFTEST) && ZC_BOOT_GUARD_SELFTEST == 2
    xTaskCreateStatic(guard_selftest_hog, "hog", ARRAY_SIZE(hog_stack), NULL, configMAX_PRIORITIES - 2, hog_stack,
                      &hog_tcb);
#endif
    zc_start_static_threads();
    APP_MARK(0x13);
    vTaskPrioritySet(NULL, zc_prio_to_os(CONFIG_MAIN_THREAD_PRIORITY));
    zc_app_main();
    APP_MARK(0x14);
    /* Main has returned. Reuse its 2048-byte stack (plus port overhead)
     * for the console, previously 1536 on trackers and 2048 on receivers. */
    vTaskPrioritySet(NULL, zc_prio_to_os(CONSOLE_THREAD_PRIORITY));
    zc_console_run();
    vTaskDelete(NULL);
}

/*
 * The JTAG pads (GPIO0 TMS, GPIO1 TDI, GPIO2 TCK) leave reset in the JTAG function without pulls. With no
 * adapter attached they float, noise clocks the debug TAP, and about one warm boot in four on the receiver
 * hung until the watchdog fired (none with an adapter driving the lines). Pull TMS and TDI up (TAP held in
 * Test-Logic-Reset) and TCK down while a pad is still JTAG; an adapter overdrives the pulls, and boards that
 * reuse the pins reconfigure them afterwards.
 */
static void zc_jtag_pads_quiet(void)
{
    volatile uint32_t *cfg01 = (volatile uint32_t *)0x40000100; /* GPIO_CFGCTL0: GPIO0 [15:0], GPIO1 [31:16] */
    volatile uint32_t *cfg23 = (volatile uint32_t *)0x40000104; /* GPIO_CFGCTL1: GPIO2 [15:0] */
    const uint32_t jtag = 0xe, pu = 1u << 4, pd = 1u << 5;      /* func_sel [12:8], PU [4], PD [5] per pad */
    uint32_t v = *cfg01;

    if (((v >> 8) & 0x1f) == jtag) v = (v & ~(pu | pd)) | pu;
    if (((v >> 24) & 0x1f) == jtag) v = (v & ~((pu | pd) << 16)) | (pu << 16);
    *cfg01 = v;
    v = *cfg23;
    if (((v >> 8) & 0x1f) == jtag) v = (v & ~(pu | pd)) | pd;
    *cfg23 = v;
}

/*
 * Brown-out reset (BL702S, the board that runs from a cell). The nPM1100 has no battery cut-off: its buck drops
 * out below about 3.05 V at the cell and stops near 2.8 V, the load goes, the cell recovers and the buck starts
 * again. The 2V8 rail then dips and returns without a clean power-on reset; trackers 1 and 3 ended a discharge
 * test (2026-12-04) in a state that only the reset pin cleared, not USB power. The chip's brown-out detector is
 * off after reset, so arm it: below 2.4 V on the rail the chip takes a power-on reset. The setting lives in the
 * always-on domain. It is armed only while the detector reads the rail as good, so a detector that reads wrong
 * cannot hold the board in reset. HBN_MISC as found at boot is kept for the dump.
 */
#ifdef ZC_BOARD_BL702S
static uint32_t bor_boot_misc;
static bool bor_armed;

static void zc_brownout_arm(void)
{
    bor_boot_misc = BL_RD_REG(HBN_BASE, HBN_MISC);
    HBN_Set_BOR_Config(ENABLE, HBN_BOR_THRES_2P4V, HBN_BOR_MODE_POR_INDEPENDENT);
    bflb_mtimer_delay_ms(2);
    if (HBN_Get_BOR_OUT_State() == RESET) {
        HBN_Set_BOR_Config(ENABLE, HBN_BOR_THRES_2P4V, HBN_BOR_MODE_POR_RELEVANT);
        bor_armed = true;
    }
}

void zc_brownout_dump(void)
{
    printk("  brown-out reset %s at 2.4 V | detector %d | HBN_MISC %08x, at boot %08x\n", bor_armed ? "armed" : "NOT armed",
           HBN_Get_BOR_OUT_State() == SET, (unsigned)BL_RD_REG(HBN_BASE, HBN_MISC), (unsigned)bor_boot_misc);
}

/*
 * Low-battery off (BL702S). The board cannot cut its own supply (the nPM1100's ship-mode pin is only a test pad),
 * so "off" is the chip's hibernate: core, radio, USB and flash down, RTC running. Only USB power brings it back.
 * SW0 is the BOOT strap and no charger pin reaches a hibernate wake pin, so the RTC wakes the chip every
 * ZC_LOWBATT_POLL_S (every ZC_LOWBATT_SLOW_POLL_S once it has been off for ZC_LOWBATT_SLOW_AFTER_S), boot2 starts
 * the app, and zc_lowbatt_wake_check() hibernates again unless the charger reports charging or an error (either
 * means VBUS is there). One such check keeps the chip awake for about 75 ms (measured, tracker 0).
 * State across those resets, lost with the supply (the app then judges the cell afresh):
 *   HBN_RSV0   the SDK's "entered hibernate" flag. Nothing else here hibernates, so the flag at boot means off.
 *   RTC        restarted from zero when the off begins: its count is the time spent off.
 *   alarm bit 0  set for the console test "ZCLBTEST", which boots again after ZC_LOWBATT_TEST_S whatever the
 *                charger says. Console "ZCLBOFF" is the real thing, taken only while the charger is seen.
 * HBN_RSV1 is the ROM's wake address and HBN_RSV2 the SDK's core clock, so neither can hold it.
 * Tested from the console on trackers 0 and 1 (2026-12-05): off across three checks with no charger, back at the
 * first check with one; pairing and the brown-out setting are as before afterwards.
 * The power thread asks for the off once the cell has read empty (0 %, 3.20 V) and unplugged for
 * ZC_LOWBATT_HOLD_MS. With the pad pull on and the reading fitted to a scope (trackers 1 and 3, 2026-12-04) a
 * reading of 3.20 V was 3.15 to 3.21 V at the cell, 6 to 8 minutes before the regulator stopped in a 12.6 h run,
 * and the reading stayed at 3.10 to 3.16 V once the regulator dropped out, so the threshold could not go lower.
 * With the pull off (battery_bl702.c) neither figure has been measured yet.
 * SW0 held at the instant of a poll starts the ROM's ISP, as at any reset; that needs the reset pin.
 */
#define ZC_LOWBATT_POLL_S 10u
#define ZC_LOWBATT_SLOW_POLL_S 30u
#define ZC_LOWBATT_SLOW_AFTER_S 600u
#define ZC_LOWBATT_HOLD_MS 10000
#define ZC_LOWBATT_TEST_S 25u

static volatile enum { LOWBATT_NONE, LOWBATT_TEST, LOWBATT_FORCED } lowbatt_console;
static bool lowbatt_off;
static struct {
    bool woke, test, chg, err;
    uint32_t flag, off_s, check_ms;
} lowbatt_last; /* the wake that started this boot, for the dump */

static uint64_t zc_lowbatt_rtc(void)
{
    uint32_t lo = 0, hi = 0;
    HBN_Get_RTC_Timer_Val(&lo, &hi);
    return ((uint64_t)hi << 32) | lo;
}

static void __attribute__((noreturn)) zc_lowbatt_hibernate(bool begin, bool test)
{
    __asm volatile("csrc mstatus, 8");
    uint32_t period = ZC_LOWBATT_POLL_S;
    if (begin) {
        bflb_rtc_disable(NULL); /* count from zero */
    } else if (zc_lowbatt_rtc() / 32768u >= ZC_LOWBATT_SLOW_AFTER_S) {
        period = ZC_LOWBATT_SLOW_POLL_S;
    }
    bflb_rtc_set_time(NULL, period * 32768u); /* alarm = now + period, RTC running */
    uint32_t alarm = BL_RD_REG(HBN_BASE, HBN_TIME_L);
    BL_WR_REG(HBN_BASE, HBN_TIME_L, test ? alarm | 1u : alarm & ~1u);
    pm_hbn_mask_all_wakeup_src();
    pm_hbn_mode_enter(PM_HBN_LEVEL_0, 0); /* 0: the alarm is already set */
    for (;;) {
    }
}

static void zc_lowbatt_wake_check(void)
{
    uint32_t flag = ZC_HBN_RSV0;
    if (flag != HBN_STATUS_ENTER_FLAG && flag != HBN_STATUS_WAKEUP_FLAG) {
        return;
    }
    uint64_t rtc = zc_lowbatt_rtc();
    uint32_t alarm = BL_RD_REG(HBN_BASE, HBN_TIME_L);
    bool test = alarm & 1u;
    struct bflb_device_s *gpio = bflb_device_get_by_name("gpio");
    bflb_gpio_init(gpio, 2, GPIO_INPUT | GPIO_PULLUP | GPIO_SMT_EN);
    bflb_gpio_init(gpio, 27, GPIO_INPUT | GPIO_PULLUP | GPIO_SMT_EN);
    bflb_mtimer_delay_ms(2);
    bool chg = !bflb_gpio_read(gpio, 2), err = !bflb_gpio_read(gpio, 27);
    uint32_t off_s = (uint32_t)(rtc / 32768u);
    if (test ? off_s < ZC_LOWBATT_TEST_S : !chg && !err) {
        zc_lowbatt_hibernate(false, test);
    }
    ZC_HBN_RSV0 = 0;
    lowbatt_last.woke = true;
    lowbatt_last.test = test;
    lowbatt_last.chg = chg;
    lowbatt_last.err = err;
    lowbatt_last.flag = flag;
    lowbatt_last.off_s = off_s;
    lowbatt_last.check_ms = (uint32_t)((uint64_t)((uint32_t)rtc - alarm) * 1000u / 32768u);
}

/* Power thread, every pass: is this the moment to switch off for an empty cell? Also true for the console test. */
bool zc_lowbatt_off_select(bool empty)
{
    static int64_t empty_since = -1;
    int64_t now = k_uptime_get();
    if (!empty) {
        empty_since = -1;
    } else if (empty_since < 0) {
        empty_since = now;
    }
    lowbatt_off = lowbatt_console != LOWBATT_NONE || (empty && now - empty_since >= ZC_LOWBATT_HOLD_MS);
    return lowbatt_off;
}

/* sys_poweroff(): returns unless this power-off is the one zc_lowbatt_off_select() asked for. */
void zc_lowbatt_poweroff(void)
{
    if (lowbatt_off) {
        zc_lowbatt_hibernate(true, lowbatt_console == LOWBATT_TEST);
    }
}

/* Console: take the low-battery off now. "ZCLBTEST" (timed) boots again after ZC_LOWBATT_TEST_S. "ZCLBOFF" stays
 * off until the charger is seen, as an empty cell does, so it is refused while no charger is seen: a board
 * without a cell on USB would stay off until its supply is cut. */
void zc_lowbatt_test(bool timed)
{
    struct bflb_device_s *gpio = bflb_device_get_by_name("gpio");
    if (!timed && bflb_gpio_read(gpio, 2) && bflb_gpio_read(gpio, 27)) {
        printk("ZCLBOFF refused: no charger seen (CHG_N and ERR_N high)\n");
        return;
    }
    printk("%s: low-battery off now\n", timed ? "ZCLBTEST" : "ZCLBOFF");
    lowbatt_console = timed ? LOWBATT_TEST : LOWBATT_FORCED;
}

void zc_lowbatt_dump(void)
{
    struct bflb_device_s *gpio = bflb_device_get_by_name("gpio");
    printk("  low-battery off at 0 %% for %d s, charger check every %u s (%u s after %u min) | CHG_N %d ERR_N %d now",
           ZC_LOWBATT_HOLD_MS / 1000, ZC_LOWBATT_POLL_S, ZC_LOWBATT_SLOW_POLL_S, ZC_LOWBATT_SLOW_AFTER_S / 60u,
           bflb_gpio_read(gpio, 2), bflb_gpio_read(gpio, 27));
    if (lowbatt_last.woke) {
        printk(" | this boot ended an off of %u s%s: charging %d, charger error %d, check %u ms after the alarm, flag %08x",
               (unsigned)lowbatt_last.off_s, lowbatt_last.test ? " (test)" : "", lowbatt_last.chg, lowbatt_last.err,
               (unsigned)lowbatt_last.check_ms, (unsigned)lowbatt_last.flag);
    }
    printk(" | HBN_IRQ_MODE %08x\n", (unsigned)BL_RD_REG(HBN_BASE, HBN_IRQ_MODE));
}
#endif

int zc_main(void)
{
    APP_MARK(0x01);
#ifdef ZC_BOARD_PCB2
    pcb2_fem_shutdown();
    bflb_gpio_set(bflb_device_get_by_name("gpio"), PCB2_LED_N); /* preload off */
#endif
    zc_jtag_pads_quiet();
    board_init();
#ifdef ZC_BOARD_BL702S
    zc_brownout_arm();
    zc_lowbatt_wake_check();
    /* The chip's always-on pad pull, on after a power-on reset, puts about 23 kOhm from VBAT_SENSE to the 2V8 rail
     * (battery_bl702.c). Off for good: the setting outlives resets, so clear it at every boot. */
    HBN_Hw_Pu_Pd_Cfg(DISABLE);
#endif
    /* boot2 leaves its 30 s watchdog running across the jump; it covers everything up to this point. */
#ifdef ZC_BOOT_GUARD
    zc_boot_guard_arm();
#else
    zc_wd_arm();
#endif
#ifdef ZC_FLASH_72M
    zc_flash_clock_72m();
#endif
    fill_ficr();
    APP_MARK(0x02);
    xTaskCreateStatic(start_task, "main", ARRAY_SIZE(start_stack), NULL, configMAX_PRIORITIES - 3, start_stack,
                      &start_tcb);
    vTaskStartScheduler();
    for (;;) {
    }
}

/*
 * Stack overflow (configCHECK_FOR_STACK_OVERFLOW 2) is detected inside the context switch with interrupts
 * masked. Spinning there froze radio and USB until a power cycle, so a tracker on battery dropped off for
 * good. Reset through boot2 instead: HBN_RSV0 = "USB" + ZC_FAULT_IAP_S opens boot2's UF2 drive briefly for a
 * USB host. Without one, boot2 falls through to the app and the tracker rejoins. printk is unsafe here,
 * because it queues to the CDC task from inside the scheduler.
 */
#define ZC_FAULT_IAP_S 8u

/*
 * BL702S SW0 drives GPIO28, the BOOT strap. A software reset taken while it is held starts the ROM ISP, which
 * waits for a host indefinitely; on battery that strands the tracker. Every software reset therefore waits for
 * SW0 to read released for 20 ms first, for at most 10 s. It reads the GLB input register directly so the fault
 * paths can call it with interrupts masked. Other boards: no-op.
 */
void zc_boot_strap_wait_release(void)
{
#if defined(ZC_BOARD_BL702S) || defined(ZC_BOARD_PCB2)
    volatile uint32_t *gpio_in = (volatile uint32_t *)0x40000180u; /* GLB_GPIO_CFGCTL30 */
    uint64_t start = bflb_mtimer_get_time_ms(), low_since = start;
    for (uint64_t now = start; now - start < 10000u; now = bflb_mtimer_get_time_ms()) {
        if (*gpio_in & (1u << 28)) {
            low_since = now;
        } else if (now - low_since >= 20u) {
            return;
        }
    }
#endif
}
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    (void)pcTaskName;
    *(volatile uint32_t *)0x4000F10C = 0xA3EE0000u;
    zc_reboot_to_boot2(ZC_BOOT2_USB(ZC_FAULT_IAP_S));
    for (;;) {
    }
}

void vApplicationMallocFailedHook(void)
{
    printk("MALLOC FAILED\n");
}
