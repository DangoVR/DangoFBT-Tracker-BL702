#!/bin/sh
# Exercise the production PCB2 driver with pad readback and a fake LMAC clock.
set -eu
cd "$(dirname "$0")/../.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
mkdir "$tmp/zephyr"
for header in zephyr/kernel.h bflb_flash.h bflb_gpio.h lmac154.h; do
    : > "$tmp/$header"
done
cc -x c -std=c11 -Wall -Wextra -Werror -I"$tmp" -Ifirmware/boards/pcb2 -Ifirmware/platform/include/receiver \
    -DZC_BOARD_PCB2=1 -DCONFIG_RADIO_TX_POWER=0 -o "$tmp/fem" - <<'C'
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include "pcb2.h"
#define printk printf
#define bflb_flash_get_jedec_id() 0
#define bflb_flash_get_size() 524288
#define LMAC154_TX_POWER_0dBm 0
#define TX (1u << 15)
#define RX (1u << 26)
#define OTHER (1u << 14)
enum { GPIO_OUTPUT=1, GPIO_INPUT=2, GPIO_SMT_EN=4, GPIO_FLOAT=8, GPIO_DRV_1=16 };
static struct bflb_device_s { int unused; } dev;
static unsigned pads = TX | RX | OTHER, power, elapsed, outputs, uart;
static bool stuck;
#define bflb_device_get_by_name(name) (&dev)
#define bflb_gpio_reset(g,p) (pads &= ~(1u << (p)))
#define bflb_gpio_set(g,p) (pads |= 1u << (p))
#define bflb_gpio_read(g,p) (!stuck && (pads & (1u << (p))))
#define bflb_gpio_pin0_31_read(g) pads
#define lmac154_getTxPower() power
#define irq_lock() 0
#define irq_unlock(k) ((void)(k))
static void k_busy_wait(unsigned us) { assert(us >= 5); elapsed += us; }
static void bflb_gpio_init(struct bflb_device_s *g, unsigned pin, unsigned cfg) {
    assert(g == &dev && pads == OTHER && cfg == 31);
    outputs |= 1u << pin;
}
void __real_bflb_gpio_uart_init(struct bflb_device_s *g, uint8_t pin, uint8_t func) {
    assert(g == &dev && func == 2); uart |= 1u << pin;
}
#include "firmware/platform/src/pcb2_fem.c"
int main(void) {
    pcb2_fem_shutdown();
    assert(outputs == (TX | RX) && pads == OTHER);
    for (unsigned i = 14; i <= 16; i++) __wrap_bflb_gpio_uart_init(&dev, i, 2);
    assert(uart == (1u << 16));
    pcb2_fem_radio(true);
    assert(!pcb2_fem_active() && !pcb2_fem_prepare_tx() && pads == OTHER);
    pcb2_fem_usb(true);
    assert(pcb2_fem_active() && pads == (OTHER | RX));
    for (power = 14; power > 0; power--) assert(!pcb2_fem_prepare_tx() && pads == (OTHER | RX));
    elapsed = 0;
    assert(pcb2_fem_prepare_tx() && pads == (OTHER | TX | RX) && elapsed >= 5);
    elapsed = 0;
    pcb2_fem_tx_done();
    assert(pads == (OTHER | RX) && elapsed >= 5);
    assert(pcb2_fem_prepare_tx());
    pcb2_fem_usb(false);
    assert(pads == (OTHER | TX | RX)); /* completion, not USB, terminates TX */
    pcb2_fem_tx_done();
    assert(!pcb2_fem_active() && !pcb2_fem_tx_ready() && pads == OTHER);
    pcb2_fem_usb(true);
    stuck = true;
    assert(!pcb2_fem_prepare_tx());
    pcb2_fem_tx_done(); /* abort */
    assert(pads == (OTHER | RX) && tx_pin_errors == 1);
    stuck = false;
    assert(pcb2_fem_prepare_tx());
    pcb2_fem_radio(false); /* reinit/OTA aborts in-flight TX */
    assert(pads == OTHER && !pcb2_fem_tx_ready());
    pcb2_fem_usb(false);
    pcb2_fem_usb(true);
    assert(pads == OTHER);
    puts("PCB2 FEM: all checks passed");
}
C
"$tmp/fem"
