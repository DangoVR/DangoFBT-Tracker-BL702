/*
 * Sipeed M0sense tracker: QMI8658A on I2C0 (SCL GPIO26, SDA GPIO27, addr 0x6A, INT1 GPIO0 unused),
 * user button SW0 on GPIO2 (active low), USB CDC console. No PMIC, battery divider or heater.
 */
#ifndef ZC_DEVICETREE_H_
#define ZC_DEVICETREE_H_

#define ZC_DT_OKAY_DT_N_PATH_zephyr_user 1

#ifdef ZC_BOARD_BL702S
#define ZC_DT_OKAY_DT_N_NODELABEL_imu_spi 1
#define ZC_DT_BUS_DT_N_NODELABEL_imu_spi DT_N_NODELABEL_spi0
#define ZC_DT_OKAY_DT_N_NODELABEL_spi0 1
#define ZC_DT_HAS_DT_N_PATH_zephyr_user__chg_gpios 1
#define ZC_DT_GPIO_PIN_DT_N_PATH_zephyr_user__chg_gpios_0 2
#define ZC_DT_GPIO_FLAGS_DT_N_PATH_zephyr_user__chg_gpios_0 (GPIO_ACTIVE_LOW | GPIO_PULL_UP)
/* LED D1 (hardware/pcb/tracker/WIRING.md section 6), driven by system/led_hw.c. Current boards bind the footprint
 * wrong. Measured on the board (pins as plain outputs): GPIO1 is the common-anode source, driven high once at boot;
 * GPIO14 sinks green and GPIO0 blue (active low, on PWM pads); red is dead. ZC_BL702S_LED_MIRRORED=0 is a revision
 * with the footprint fixed: anode on 2V7, sinks R = GPIO14, G = GPIO0, B = GPIO1. */
#ifndef ZC_BL702S_LED_MIRRORED
#define ZC_BL702S_LED_MIRRORED 1
#endif
#if ZC_BL702S_LED_MIRRORED
#define ZC_LED_SOURCE_PIN 1
#define ZC_LED_GREEN_PIN 14
#define ZC_LED_BLUE_PIN 0
#else
#define ZC_LED_RED_PIN 14
#define ZC_LED_GREEN_PIN 0
#define ZC_LED_BLUE_PIN 1
#endif
/* SW0 (WIRING.md section 4): GPIO28 is the BOOT strap. R4 pulls it down; it reads high while pressed. No pull. */
#define ZC_DT_OKAY_DT_N_ALIAS_sw0 1
#define ZC_DT_HAS_DT_N_ALIAS_sw0__gpios 1
#define ZC_DT_GPIO_PIN_DT_N_ALIAS_sw0__gpios_0 28
#define ZC_DT_GPIO_FLAGS_DT_N_ALIAS_sw0__gpios_0 GPIO_ACTIVE_HIGH
#define DT_FOREACH_PROP_ELEM(node, prop, fn) LISTIFY(DT_PROP_LEN(node, prop), ZC_PROP_ELEM, (), node, prop, fn)
#define ZC_PROP_ELEM(i, node, prop, fn) fn(node, prop, i)
#else
#define ZC_I2C0_SCL_PIN 26
#define ZC_I2C0_SDA_PIN 27



/* sw0: GPIO2, GPIO_ACTIVE_LOW | GPIO_PULL_UP. GPIO2 is JTAG TCK: ZC_JTAG_SAFE builds (board 4 bring-up)
 * leave it to the debugger. */
#ifndef ZC_JTAG_SAFE
#define ZC_DT_OKAY_DT_N_ALIAS_sw0 1
#define ZC_DT_HAS_DT_N_ALIAS_sw0__gpios 1
#define ZC_DT_GPIO_PIN_DT_N_ALIAS_sw0__gpios_0 2
#define ZC_DT_GPIO_FLAGS_DT_N_ALIAS_sw0__gpios_0 (1 | 0x10)
#endif

/* imu: i2c0 @ 0x6A */
#define ZC_DT_OKAY_DT_N_NODELABEL_imu 1
#define ZC_DT_REG_DT_N_NODELABEL_imu 0x6A
#define ZC_DT_BUS_DT_N_NODELABEL_imu DT_N_NODELABEL_i2c0
#define ZC_DT_OKAY_DT_N_NODELABEL_i2c0 1
#endif

#define ZC_DT_OKAY_DT_N_CHOSEN_zephyr_console 1
#define ZC_DT_COMPAT_DT_N_CHOSEN_zephyr_console__zephyr_cdc_acm_uart 1
#define ZC_DT_OKAY_DT_N_NODELABEL_zephyr_udc0 1
#define ZC_DT_OKAY_DT_N_NODELABEL_gpio0 1
#define ZC_DT_PROP_DT_N_NODELABEL_gpio0__port 0

/* retained memory (fork retained.c): parent region = platform .noinit_data buffer */
#define ZC_RETAINED_RAM_SIZE 3072 /* fork retained.c limit */
#define ZC_DT_OKAY_DT_N_ALIAS_retainedmemdevice 1
#define ZC_DT_PARENT_DT_N_ALIAS_retainedmemdevice DT_N_ZC_RETAINED
#define ZC_DT_REG_DT_N_ZC_RETAINED ((uintptr_t)zc_retained_ram)
#ifndef __ASSEMBLER__
#include <stdint.h>
extern uint8_t zc_retained_ram[];
#endif

/* chosen flash controller = the BL702 flash device */
#define __zc_dev_DT_N_CHOSEN_zephyr_flash_controller zc_flash_dev

struct device;
#define ZC_DECL_DEV(sym) extern const struct device sym
ZC_DECL_DEV(__zc_dev_DT_N_CHOSEN_zephyr_console);
ZC_DECL_DEV(__zc_dev_DT_N_NODELABEL_gpio0);
ZC_DECL_DEV(__zc_dev_DT_N_NODELABEL_zephyr_udc0);
ZC_DECL_DEV(__zc_dev_DT_N_NODELABEL_i2c0);
ZC_DECL_DEV(__zc_dev_DT_N_NODELABEL_spi0);
ZC_DECL_DEV(zc_flash_dev);
#endif
