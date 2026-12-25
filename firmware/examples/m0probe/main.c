/*
 * M0sense (BL702S) board probe: RGB LED, user button, QMI8658A on I2C, USB CDC console.
 *
 * Pins (M0Sense schematic V1): LED R/G/B = GPIO25/24/23 active low, button = GPIO2
 * (to GND), IMU SCL/SDA = GPIO26/27, IMU INT1 = GPIO0.
 */
#include "bflb_efuse.h"
#include "bflb_gpio.h"
#include "bflb_i2c.h"
#include "bflb_mtimer.h"
#include "board.h"
#include "bl702_glb.h"

#include "FreeRTOS.h"
#include "task.h"

#include "usb_console.h"

#define PIN_LED_R  GPIO_PIN_25
#define PIN_LED_G  GPIO_PIN_24
#define PIN_LED_B  GPIO_PIN_23
#define PIN_BUTTON GPIO_PIN_2
#define PIN_SCL    GPIO_PIN_26
#define PIN_SDA    GPIO_PIN_27
#define PIN_INT1   GPIO_PIN_0

/* Boot progress marker in HBN_RSV3 (0x4000F10C), readable over JTAG; boot2 uses 0xB2xxxxxx. */
#define APP_MARK(v) (*(volatile uint32_t *)0x4000F10C = 0xA0000000u | (v))

static struct bflb_device_s *gpio;
static struct bflb_device_s *i2c0;
static uint8_t mac[8];

static void led_set(bool r, bool g, bool b)
{
    r ? bflb_gpio_reset(gpio, PIN_LED_R) : bflb_gpio_set(gpio, PIN_LED_R);
    g ? bflb_gpio_reset(gpio, PIN_LED_G) : bflb_gpio_set(gpio, PIN_LED_G);
    b ? bflb_gpio_reset(gpio, PIN_LED_B) : bflb_gpio_set(gpio, PIN_LED_B);
}

static int i2c_read_reg(uint8_t addr, uint8_t reg, uint8_t *buf, uint16_t len)
{
    struct bflb_i2c_msg_s msgs[2] = {
        { .addr = addr, .flags = I2C_M_NOSTOP, .buffer = &reg, .length = 1 },
        { .addr = addr, .flags = I2C_M_READ, .buffer = buf, .length = len },
    };
    return bflb_i2c_transfer(i2c0, msgs, 2);
}

/*
 * Ask our boot2 for USB IAP: "USB" + wait seconds (0 = boot2 default) in HBN_RSV0, which
 * the ROM leaves alone on a software power-on reset (checked against the mask-ROM dump).
 */
static void reboot_to_usb_iap(void)
{
    *(volatile uint32_t *)0x4000F100 = 0x00425355;
    __asm volatile("fence" ::: "memory");
    GLB_SW_POR_Reset();
}

static void probe_task(void *param)
{
    uint32_t n = 0;

    APP_MARK(0x04);
    for (;;) {
        uint8_t who[2] = { 0, 0 };
        int r6a, r6b;
        int c;

        led_set((n % 3) == 0, (n % 3) == 1, (n % 3) == 2);

        r6a = i2c_read_reg(0x6A, 0x00, &who[0], 1);
        r6b = i2c_read_reg(0x6B, 0x00, &who[1], 1);

        usb_console_printf("m0probe n=%lu mac=%02X%02X%02X%02X%02X%02X%02X%02X btn=%d int1=%d "
                           "imu6A=%d/%02X imu6B=%d/%02X t=%lu\r\n",
                           (unsigned long)n, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], mac[6], mac[7],
                           !bflb_gpio_read(gpio, PIN_BUTTON), bflb_gpio_read(gpio, PIN_INT1),
                           r6a, who[0], r6b, who[1], (unsigned long)bflb_mtimer_get_time_ms());

        for (int t = 0; t < 25; t++) {
            if (usb_console_iap_requested()) {
                reboot_to_usb_iap();
            }
            while ((c = usb_console_getc()) >= 0) {
                if (c == 'r') {
                    usb_console_printf("reset\r\n");
                    vTaskDelay(pdMS_TO_TICKS(100));
                    GLB_SW_POR_Reset();
                } else if (c == 'b') {
                    usb_console_printf("reboot to boot2 USB IAP\r\n");
                    vTaskDelay(pdMS_TO_TICKS(100));
                    reboot_to_usb_iap();
                }
            }
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        n++;
    }
}

int main(void)
{
    APP_MARK(0x01);
    board_init();
    APP_MARK(0x02);

    gpio = bflb_device_get_by_name("gpio");
    bflb_gpio_init(gpio, PIN_LED_R, GPIO_OUTPUT | GPIO_FLOAT | GPIO_SMT_EN | GPIO_DRV_0);
    bflb_gpio_init(gpio, PIN_LED_G, GPIO_OUTPUT | GPIO_FLOAT | GPIO_SMT_EN | GPIO_DRV_0);
    bflb_gpio_init(gpio, PIN_LED_B, GPIO_OUTPUT | GPIO_FLOAT | GPIO_SMT_EN | GPIO_DRV_0);
    led_set(false, false, false);
#ifndef M0PROBE_JTAG_SAFE /* GPIO2/GPIO0 are JTAG TCK/TMS: leave them alone in debug builds */
    bflb_gpio_init(gpio, PIN_BUTTON, GPIO_INPUT | GPIO_PULLUP | GPIO_SMT_EN | GPIO_DRV_0);
    bflb_gpio_init(gpio, PIN_INT1, GPIO_INPUT | GPIO_FLOAT | GPIO_SMT_EN | GPIO_DRV_0);
#endif

    bflb_gpio_init(gpio, PIN_SCL, GPIO_FUNC_I2C0 | GPIO_ALTERNATE | GPIO_PULLUP | GPIO_SMT_EN | GPIO_DRV_1);
    bflb_gpio_init(gpio, PIN_SDA, GPIO_FUNC_I2C0 | GPIO_ALTERNATE | GPIO_PULLUP | GPIO_SMT_EN | GPIO_DRV_1);
    i2c0 = bflb_device_get_by_name("i2c0");
    bflb_i2c_init(i2c0, 400000);

    bflb_efuse_get_chipid(mac);
    usb_console_init(mac);
    APP_MARK(0x03);

    xTaskCreate(probe_task, "probe", 1024, NULL, 10, NULL);
    vTaskStartScheduler();
    for (;;) {
    }
}
