/*
 * Subset of Zephyr's device_next USB API (zephyr/usb/usbd.h) for the fork's receiver usb.c.
 * Descriptor/configuration objects are accepted as-is; the BL702 backend (platform zc_usb.c,
 * CherryUSB) builds the real descriptors and delivers USBD_MSG_* from thread context.
 */
#ifndef ZCOMPAT_USB_USBD_H_
#define ZCOMPAT_USB_USBD_H_
#include <stdbool.h>
#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/usb/usb_ch9.h>

#define USBD_SUPPORTS_HIGH_SPEED 0

enum usbd_speed {
    USBD_SPEED_FS,
    USBD_SPEED_HS,
};

enum usbd_msg_type {
    USBD_MSG_VBUS_READY,
    USBD_MSG_VBUS_REMOVED,
    USBD_MSG_RESUME,
    USBD_MSG_SUSPEND,
    USBD_MSG_RESET,
    USBD_MSG_SOF,
    USBD_MSG_UDC_ERROR,
    USBD_MSG_STACK_ERROR,
    USBD_MSG_CDC_ACM_LINE_CODING,
    USBD_MSG_CDC_ACM_CONTROL_LINE_STATE,
    USBD_MSG_DFU_APP_DETACH,
    USBD_MSG_DFU_DOWNLOAD_COMPLETED,
    USBD_MSG_CONFIGURATION,
    USBD_MSG_MAX_NUMBER,
};

struct usbd_msg {
    enum usbd_msg_type type;
    int status;
    union {
        const struct device *dev;
    };
};

struct usbd_context;
typedef void (*usbd_msg_cb_t)(struct usbd_context *const ctx, const struct usbd_msg *const msg);

struct usbd_context {
    const char *name;
    const struct device *dev;
    struct usb_device_descriptor *fs_desc;
    void *hs_desc;
    usbd_msg_cb_t msg_cb;
    bool initialized;
    bool enabled;
};

enum usbd_str_desc_utype {
    USBD_DUT_STRING_LANG,
    USBD_DUT_STRING_MANUFACTURER,
    USBD_DUT_STRING_PRODUCT,
    USBD_DUT_STRING_SERIAL_NUMBER,
    USBD_DUT_STRING_CONFIG,
    USBD_DUT_STRING_INTERFACE,
};

struct usbd_desc_node {
    const void *ptr;
    uint8_t utype;
};

struct usbd_config_node {
    uint8_t attrib;
    uint8_t max_power;
    struct usbd_desc_node *str_desc_nd;
};

#define USBD_DESC_LANG_DEFINE(name) static struct usbd_desc_node name = { .utype = USBD_DUT_STRING_LANG }
#define USBD_DESC_STRING_DEFINE(d_name, d_string, d_utype)                                                           \
    static struct usbd_desc_node d_name = { .ptr = d_string, .utype = d_utype }
#define USBD_DESC_MANUFACTURER_DEFINE(d_name, d_string) USBD_DESC_STRING_DEFINE(d_name, d_string, USBD_DUT_STRING_MANUFACTURER)
#define USBD_DESC_PRODUCT_DEFINE(d_name, d_string) USBD_DESC_STRING_DEFINE(d_name, d_string, USBD_DUT_STRING_PRODUCT)
#define USBD_DESC_SERIAL_NUMBER_DEFINE(d_name) USBD_DESC_STRING_DEFINE(d_name, NULL, USBD_DUT_STRING_SERIAL_NUMBER)
#define USBD_DESC_CONFIG_DEFINE(name, d_string) USBD_DESC_STRING_DEFINE(name, d_string, USBD_DUT_STRING_CONFIG)
#define USBD_CONFIGURATION_DEFINE(name, _attrib, _power, _desc_nd)                                                    \
    static struct usbd_config_node name = { .attrib = (_attrib), .max_power = (_power), .str_desc_nd = (_desc_nd) }

int usbd_add_descriptor(struct usbd_context *uds_ctx, struct usbd_desc_node *dn);
int usbd_add_configuration(struct usbd_context *uds_ctx, enum usbd_speed speed, struct usbd_config_node *cd);
int usbd_register_all_classes(struct usbd_context *uds_ctx, enum usbd_speed speed, uint8_t cfg,
                              const char *const blocklist[]);
int usbd_device_set_code_triple(struct usbd_context *uds_ctx, enum usbd_speed speed, uint8_t base_class,
                                uint8_t subclass, uint8_t protocol);
int usbd_msg_register_cb(struct usbd_context *uds_ctx, usbd_msg_cb_t cb);
int usbd_init(struct usbd_context *uds_ctx);
int usbd_enable(struct usbd_context *uds_ctx);
int usbd_disable(struct usbd_context *uds_ctx);
bool usbd_can_detect_vbus(struct usbd_context *uds_ctx);
const char *usbd_msg_type_string(enum usbd_msg_type type);
#endif
