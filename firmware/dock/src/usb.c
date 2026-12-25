#include "dock.h"
#include "pico/unique_id.h"
#include "tusb.h"

static const tusb_desc_device_t device = {
    .bLength = sizeof(device), .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0210, .bMaxPacketSize0 = 64,
    .idVendor = 0xcafe, .idProduct = 0x7023, // Development only
    .bcdDevice = 0x0100, .iManufacturer = 1, .iProduct = 2, .iSerialNumber = 3,
    .bNumConfigurations = 1
};
static const uint8_t hid[] = { TUD_HID_REPORT_DESC_GENERIC_INOUT(64) };
static const uint8_t config[] = {
    TUD_CONFIG_DESCRIPTOR(1, 2, 0, TUD_CONFIG_DESC_LEN + TUD_HID_INOUT_DESC_LEN + TUD_VENDOR_DESC_LEN, 0, 100),
    TUD_HID_INOUT_DESCRIPTOR(0, 0, HID_ITF_PROTOCOL_NONE, sizeof hid, 1, 0x81, 64, 1),
    TUD_VENDOR_DESCRIPTOR(1, 4, 2, 0x82, 64)
};

uint8_t const *tud_descriptor_device_cb(void) { return (uint8_t const *)&device; }
uint8_t const *tud_descriptor_configuration_cb(uint8_t index) { return config; }
uint8_t const *tud_hid_descriptor_report_cb(uint8_t instance) { return hid; }

uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t langid) {
    static uint16_t desc[32];
    char serial[2 * PICO_UNIQUE_BOARD_ID_SIZE_BYTES + 1];
    const char *strings[] = {NULL, "DangoFBT", "DangoFBT-Dock", serial, "CMSIS-DAP v2"};
    unsigned n = 1;
    if (index == 0) desc[1] = 0x0409;
    else {
        if (index >= 5) return NULL;
        if (index == 3) pico_get_unique_board_id_string(serial, sizeof serial);
        for (n = 0; n < 31 && strings[index][n]; ++n)
            desc[n + 1] = strings[index][n];
    }
    desc[0] = (TUSB_DESC_STRING << 8) | (2 * n + 2);
    return desc;
}

static Report response;
static bool pending;

uint16_t tud_hid_get_report_cb(uint8_t instance, uint8_t id, hid_report_type_t type,
                               uint8_t *buffer, uint16_t len) {
    return 0;
}

void tud_hid_set_report_cb(uint8_t instance, uint8_t id, hid_report_type_t type,
                           uint8_t const *buffer, uint16_t len) {
    if (id || type != HID_REPORT_TYPE_OUTPUT || len != sizeof(Report) || pending) return;
    Report request;
    memcpy(&request, buffer, sizeof request);
    dock_command(&request, &response);
    pending = true;
}

void usb_task(void) {
    if (!tud_mounted()) {
        pending = false;
        dock_release();
        return;
    }
    if (pending && tud_hid_ready() && tud_hid_report(0, &response, sizeof response))
        pending = false;
}

void tud_umount_cb(void) { pending = false; dock_release(); }
void tud_suspend_cb(bool remote_wakeup_en) { pending = false; dock_release(); }

// Microsoft OS 2.0 descriptor set. Bind only interface 1 to WinUSB and
// publish the CMSIS-DAP v2 interface GUID. Interface 0 stays standard HID.
enum { WINUSB_REQUEST = 1 };
static const struct __attribute__((packed)) {
    uint8_t set[10], configuration[8], function[8], compatible_id[20];
    uint16_t property[4], name[21], data_size, guid[40];
} winusb = {
    .set = {10, 0, 0, 0, U32_TO_U8S_LE(0x06030000), U16_TO_U8S_LE(sizeof winusb)},
    .configuration = {8, 0, 1, 0, 0, 0, 168, 0},
    .function = {8, 0, 2, 0, 1, 0, 160, 0},
    .compatible_id = {20, 0, 3, 0, 'W', 'I', 'N', 'U', 'S', 'B'},
    .property = {132, 4, 7, 42}, // REG_MULTI_SZ
    .name = u"DeviceInterfaceGUIDs",
    .data_size = 80,
    .guid = u"{CDB3B5AD-293B-4663-AA36-1AAE46463776}\0"
};
_Static_assert(sizeof winusb == 178, "MS descriptor length");

uint8_t const *tud_descriptor_bos_cb(void) {
    static const uint8_t bos[] = {
        TUD_BOS_DESCRIPTOR(TUD_BOS_DESC_LEN + TUD_BOS_MICROSOFT_OS_DESC_LEN, 1),
        TUD_BOS_MS_OS_20_DESCRIPTOR(sizeof winusb, WINUSB_REQUEST)
    };
    return bos;
}

bool tud_vendor_control_xfer_cb(uint8_t rhport, uint8_t stage, tusb_control_request_t const *req) {
    if (req->bmRequestType != 0xc0 || req->bRequest != WINUSB_REQUEST || req->wIndex != 7)
        return false;
    return stage != CONTROL_STAGE_SETUP ||
           tud_control_xfer(rhport, req, (void *)&winusb, sizeof winusb);
}
