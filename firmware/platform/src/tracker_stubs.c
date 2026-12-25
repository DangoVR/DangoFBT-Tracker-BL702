/*
 * Tracker platform pieces for fork features whose nRF hardware the M0sense lacks:
 *   - retained RAM region (fork retained.c): a .noinit_data buffer, kept across warm resets;
 *   - UICR CUSTOMER (fork customer_info.c): erased, i.e. not provisioned;
 *   - sys_poweroff: no wake source wired, so halt with interrupts off until reset/power cycle.
 */
#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/sys/poweroff.h>
#include <hal/nrf_uicr.h>

#include "retained.h"
#include "zc_uf2_entry.h"
#include "zc_watchdog.h"

BUILD_ASSERT(sizeof(struct retained_data) <= ZC_RETAINED_RAM_SIZE, "grow ZC_RETAINED_RAM_SIZE");

uint8_t zc_retained_ram[sizeof(struct retained_data)] __attribute__((section(".noinit_data"), aligned(8)));

const NRF_UICR_Type zc_nrf_uicr = {
    .RESERVED = { [0 ... 31] = 0xFFFFFFFFu },
    .CUSTOMER = { [0 ... 31] = 0xFFFFFFFFu },
};

void sys_poweroff(void)
{
#ifdef ZC_BOARD_BL702S
    /* Button shutdown takes its own PDS path in zc_button_off.c. Here an empty cell
     * hibernates until the charger is seen. Other requests keep the boot2 USB window. */
    zc_lowbatt_poweroff();
    zc_reboot_to_boot2(ZC_BOOT2_USB(0));
    __builtin_unreachable();
#else
    (void)irq_lock();
    zc_wd_planned_off();
    for (;;) {
        __asm__ volatile("wfi");
    }
#endif
}

/*
 * Heartbeat: the fork's tracker LED driver has no M0sense LED described, so the port blinks the
 * green LED (GPIO24, active low) 100 ms every second while the scheduler runs. A dark board means
 * the firmware is not running (bricked / needs recovery flashing).
 */
#include <zephyr/drivers/gpio.h>
#ifdef ZC_BOARD_BL702S
/* WIRING.md: GPIO15 BAT_SENSE_EN push-pull, low = divider off. ERR_N (GPIO27) is an nPM1100 open-drain output
 * that nothing reads yet; the pull-up keeps it from floating. CHG_N, SW0 and the LED pins belong to the fork's
 * drivers (zc_devicetree.h). */
static int board_pins_init(void)
{
    gpio_pin_configure(&zc_gpio_port, 15, GPIO_OUTPUT | GPIO_OUTPUT_INIT_LOW);
    gpio_pin_configure(&zc_gpio_port, 27, GPIO_INPUT | GPIO_PULL_UP);
    return 0;
}
SYS_INIT(board_pins_init, APPLICATION, 20);
#else
#define ZC_HEARTBEAT_PIN 24

volatile uint32_t zc_heartbeat_ticks;

static void heartbeat_fn(struct k_timer *t)
{
    static uint8_t phase;
    (void)t;
    gpio_pin_set_raw(&zc_gpio_port, ZC_HEARTBEAT_PIN, phase != 0); /* low = on */
    phase = (uint8_t)((phase + 1) % 10);
    zc_heartbeat_ticks++;
}
K_TIMER_DEFINE(heartbeat_timer, heartbeat_fn, NULL);

static int heartbeat_init(void)
{
    gpio_pin_configure(&zc_gpio_port, ZC_HEARTBEAT_PIN, GPIO_OUTPUT | GPIO_OUTPUT_INIT_HIGH);
    k_timer_start(&heartbeat_timer, K_MSEC(100), K_MSEC(100));
    return 0;
}
SYS_INIT(heartbeat_init, APPLICATION, 99);
#endif
