#include "zc_ram_image.h"

/* BL702 USB v1 device controller, endpoint level, polled. Register sequences are
 * those of the SDK driver the app ran (drivers/lhal/src/bflb_usb_v1.c), so the
 * controller stays exactly as enumerated: address, configuration, endpoint
 * types and data toggles are never written here. The CPU line stays disabled. */
#define USB 0x4000d800u
#define REG(o) (*(volatile uint32_t *)(USB + (o)))
#define CONFIG 0x000u
#define INT_EN 0x020u
#define INT_STS 0x024u
#define INT_MASK 0x028u
#define INT_CLEAR 0x02cu
#define EP_CFG(i) (0x040u + 4u * ((i) - 1u))
#define FIFO_STATUS(i) (0x104u + 0x10u * (i))
#define TX_FIFO(i) (0x108u + 0x10u * (i))
#define RX_FIFO(i) (0x10cu + 0x10u * (i))
/* usb_config: EP0 software control */
#define EP0_SIZE_SHIFT 16
#define EP0_SIZE_MASK (0xffu << EP0_SIZE_SHIFT)
#define EP0_STALL (1u << 24)
#define EP0_NACK_IN (1u << 25)
#define EP0_NACK_OUT (1u << 26)
#define EP0_RDY (1u << 27)
#define EP0_STS_RDY (1u << 28)
/* epN_config */
#define EP_STALL (1u << 16)
#define EP_NACK (1u << 17)
#define EP_RDY (1u << 18)
#define EP_STS_RDY (1u << 19)
#define EVENTS (USBHW_RESET | USBHW_SETUP | USBHW_EP0_IN | USBHW_EP0_OUT)

void usbhw_init(void)
{
    /* The app's driver already enables and unmasks these; status latches either way. */
    REG(INT_EN) |= EVENTS;
    REG(INT_MASK) &= ~EVENTS;
}
uint32_t usbhw_events(void)
{
    uint32_t s = REG(INT_STS) & EVENTS;
    if (s) REG(INT_CLEAR) |= s; /* as bflb_usb_int_clear */
    return s;
}
bool usbhw_busy(unsigned ep)
{
    return ep ? (REG(EP_CFG(ep)) & EP_STS_RDY) != 0 : (REG(CONFIG) & EP0_STS_RDY) != 0;
}
unsigned usbhw_rx_count(unsigned ep) { return (REG(FIFO_STATUS(ep)) >> 16) & 0x7fu; }
void usbhw_read(unsigned ep, uint8_t *p, unsigned n)
{
    volatile uint8_t *fifo = (volatile uint8_t *)(USB + RX_FIFO(ep));
    while (n--) *p++ = *fifo;
}
void usbhw_arm(unsigned ep)
{
    if (!ep) REG(CONFIG) = (REG(CONFIG) | EP0_RDY | EP0_NACK_OUT | EP0_NACK_IN) & ~EP0_STALL;
    else REG(EP_CFG(ep)) = (REG(EP_CFG(ep)) | EP_RDY | EP_NACK) & ~EP_STALL;
}
void usbhw_write(unsigned ep, const uint8_t *p, unsigned n)
{
    if (!ep) /* the driver's 1-byte special case; otherwise the 64-byte EP0 size */
        REG(CONFIG) = (REG(CONFIG) & ~EP0_SIZE_MASK) | (n == 1 ? 1u : 64u) << EP0_SIZE_SHIFT;
    volatile uint8_t *fifo = (volatile uint8_t *)(USB + TX_FIFO(ep));
    while (n--) *fifo = *p++;
    usbhw_arm(ep);
}
void usbhw_stall0(void) { REG(CONFIG) |= EP0_RDY | EP0_NACK_OUT | EP0_NACK_IN | EP0_STALL; }
