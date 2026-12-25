/* DangoFBT-Receiver PCB2. All sends, including immediate replies, go through
 * radio_tx; hardware auto-ACK is disabled. TXEN takes priority over RXEN. */
#include <zephyr/kernel.h>
#include "bflb_flash.h"
#include "lmac154.h"
#include "pcb2_gpio.h"
#include "pcb2_fem.h"

#define FEM_SETTLE_US 5
_Static_assert(CONFIG_RADIO_TX_POWER == 0, "PCB2 requires 0 dBm at the BL702 output");

/* bl702dk board_init() still needs its console device, but must never mux the pads. */
void __real_bflb_gpio_uart_init(struct bflb_device_s *gpio, uint8_t pin, uint8_t func);
void __wrap_bflb_gpio_uart_init(struct bflb_device_s *gpio, uint8_t pin, uint8_t func)
{
    if (pin != PCB2_LED_N && pin != PCB2_TXEN && pin != PCB2_RXEN) {
        __real_bflb_gpio_uart_init(gpio, pin, func);
    }
}

static struct bflb_device_s *gpio;
static bool radio_enabled, usb_awake, transmitting;
static uint32_t tx_count, tx_pin_errors;

/* Called in the radio ISR or with IRQs masked. Keep RXEN asserted across TX. */
static void listen_or_shutdown(void)
{
    bflb_gpio_reset(gpio, PCB2_TXEN);
    transmitting = false;
    if (pcb2_fem_active()) {
        bflb_gpio_set(gpio, PCB2_RXEN);
        k_busy_wait(FEM_SETTLE_US);
    } else {
        bflb_gpio_reset(gpio, PCB2_RXEN);
    }
}

void pcb2_fem_radio(bool enabled)
{
    if (!gpio) gpio = bflb_device_get_by_name("gpio");
    radio_enabled = enabled;
    listen_or_shutdown(); /* includes explicit resetTx during reinit/stop */
}

void pcb2_fem_usb(bool awake)
{
    if (usb_awake == awake) return;
    unsigned key = irq_lock();
    usb_awake = awake;
    /* Don't truncate an in-flight packet. Its completion will honor suspend. */
    if (radio_enabled && !transmitting) listen_or_shutdown();
    irq_unlock(key);
}

bool pcb2_fem_active(void)
{
    return radio_enabled && usb_awake;
}

bool pcb2_fem_tx_ready(void)
{
    return pcb2_fem_active() && lmac154_getTxPower() == LMAC154_TX_POWER_0dBm;
}

bool pcb2_fem_prepare_tx(void)
{
    if (!pcb2_fem_tx_ready()) return false;
    transmitting = true;
    bflb_gpio_set(gpio, PCB2_TXEN);
    k_busy_wait(FEM_SETTLE_US);
    if (!bflb_gpio_read(gpio, PCB2_TXEN)) {
        tx_pin_errors++;
        return false; /* caller dispatches TX_ABORTED, which clears TXEN */
    }
    tx_count++;
    return true;
}

void pcb2_fem_tx_done(void)
{
    listen_or_shutdown();
}

void pcb2_fem_dump(void)
{
    uint32_t levels = bflb_gpio_pin0_31_read(bflb_device_get_by_name("gpio"));
    printk("  PCB2 RFX2401C | BL702 TX %d dBm | GPIO15/26 level %u/%u | PA starts %u pin errors %u | flash %06x %u B\n",
           (int)lmac154_getTxPower(), (unsigned)(levels >> PCB2_TXEN & 1), (unsigned)(levels >> PCB2_RXEN & 1),
           (unsigned)tx_count, (unsigned)tx_pin_errors, (unsigned)bflb_flash_get_jedec_id(), (unsigned)bflb_flash_get_size());
}
