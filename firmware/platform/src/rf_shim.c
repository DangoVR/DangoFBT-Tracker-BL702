/*
 * Glue so bl_iot_sdk's prebuilt liblmac154.a / libbl702_rf.a link against bouffalo_sdk.
 *
 * libbl702_rf.a runs its calibration as the handler of IRQ 3 (machine software interrupt):
 * it saves the current IRQ 3 handler with bl_irq_handler_get(), registers its own, pends
 * CLIC INTIP[3] itself, then unregisters and restores the old one. FreeRTOS here yields
 * with ecall, so IRQ 3 is otherwise unused.
 */
#include <stdint.h>
#include <stddef.h>
#include "bflb_irq.h"

extern struct bflb_irq_info_s g_irqvector[];
extern void arch_delay_us(uint32_t cnt);
extern void arch_delay_ms(uint32_t cnt);

static void shim_isr(int irq, void *arg)
{
    (void)irq;
    ((void (*)(void))arg)();
}

void bl_irq_register(int irqnum, void *handler)
{
    bflb_irq_attach(irqnum, shim_isr, handler);
}

void bl_irq_unregister(int irqnum, void *handler)
{
    (void)handler;
    bflb_irq_detach(irqnum);
}

void bl_irq_handler_get(int irqnum, void **handler)
{
    *handler = (g_irqvector[irqnum].handler == shim_isr) ? g_irqvector[irqnum].arg : NULL;
}

void BL702_Delay_US(uint32_t cnt)
{
    arch_delay_us(cnt);
}

void BL702_Delay_MS(uint32_t cnt)
{
    arch_delay_ms(cnt);
}
