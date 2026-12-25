#pragma once
#include "pcb2.h"
#include "bflb_gpio.h"

/* Preload both latches before enabling either driver.
 * External 10k pull-downs hold the RFX2401C off while the pads are high-Z. */
static inline void pcb2_fem_shutdown(void)
{
    struct bflb_device_s *g = bflb_device_get_by_name("gpio");
    bflb_gpio_reset(g, PCB2_TXEN);
    bflb_gpio_reset(g, PCB2_RXEN);
    uint32_t cfg = GPIO_OUTPUT | GPIO_FLOAT | GPIO_DRV_1;
#ifdef ZC_BOARD_PCB2
    /* The app also senses pad levels. boot2 only holds the FEM in shutdown. */
    cfg |= GPIO_INPUT | GPIO_SMT_EN;
#endif
    bflb_gpio_init(g, PCB2_TXEN, cfg);
    bflb_gpio_init(g, PCB2_RXEN, cfg);
}
