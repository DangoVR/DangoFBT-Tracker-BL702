/* Both receivers reserve GPIO0/1/2/9 for JTAG. */
#ifndef ZC_DEVICETREE_H_
#define ZC_DEVICETREE_H_
#define ZC_DT_OKAY_DT_N_ALIAS_led0 1
#define ZC_DT_HAS_DT_N_ALIAS_led0__gpios 1
#define ZC_DT_GPIO_FLAGS_DT_N_ALIAS_led0__gpios_0 1 /* GPIO_ACTIVE_LOW */
#ifdef ZC_BOARD_PCB2
#include "pcb2.h"
#define ZC_DT_GPIO_PIN_DT_N_ALIAS_led0__gpios_0 PCB2_LED_N
#define ZC_DT_OKAY_DT_N_ALIAS_sw0 1
#define ZC_DT_HAS_DT_N_ALIAS_sw0__gpios 1
#define ZC_DT_GPIO_PIN_DT_N_ALIAS_sw0__gpios_0 PCB2_BOOT
#define ZC_DT_GPIO_FLAGS_DT_N_ALIAS_sw0__gpios_0 GPIO_ACTIVE_HIGH /* external pull-down */
#else
#define ZC_DT_GPIO_PIN_DT_N_ALIAS_led0__gpios_0 25
#define ZC_DT_OKAY_DT_N_ALIAS_led1 1
#define ZC_DT_HAS_DT_N_ALIAS_led1__gpios 1
#define ZC_DT_GPIO_PIN_DT_N_ALIAS_led1__gpios_0 24
#define ZC_DT_GPIO_FLAGS_DT_N_ALIAS_led1__gpios_0 1
#define ZC_DT_OKAY_DT_N_ALIAS_led2 1
#define ZC_DT_HAS_DT_N_ALIAS_led2__gpios 1
#define ZC_DT_GPIO_PIN_DT_N_ALIAS_led2__gpios_0 23
#define ZC_DT_GPIO_FLAGS_DT_N_ALIAS_led2__gpios_0 1
#endif
#define ZC_DT_OKAY_DT_N_NODELABEL_hid_dev_0 1
#define ZC_DT_OKAY_DT_N_CHOSEN_zephyr_console 1
#define ZC_DT_COMPAT_DT_N_CHOSEN_zephyr_console__zephyr_cdc_acm_uart 1
#define ZC_DT_OKAY_DT_N_NODELABEL_usbd 1
#define ZC_DT_OKAY_DT_N_NODELABEL_gpio0 1

struct device;
#define ZC_DECL_DEV(sym) extern const struct device sym
ZC_DECL_DEV(__zc_dev_DT_N_CHOSEN_zephyr_console);
ZC_DECL_DEV(__zc_dev_DT_N_NODELABEL_hid_dev_0);
ZC_DECL_DEV(__zc_dev_DT_N_NODELABEL_gpio0);
ZC_DECL_DEV(__zc_dev_DT_N_NODELABEL_zephyr_udc0);
#endif
