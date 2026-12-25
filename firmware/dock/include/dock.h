#pragma once
#include <stdbool.h>
#include <stdint.h>

enum opcode {
    GET_INFO = 1, GET_STATUS, GET_PRESENT, GET_SIGNALS, GET_ORIENTATION,
    RESET = 0x10, ENTER_ISP, BOOT_APP, DETECT_ORIENTATION, SET_ORIENTATION, RELEASE,
    GET_RESULT, ARM_SWD, GET_VIO = 0x20, SET_VIO, RECORD_TP1,
    SET_LED = 0x30, IDENTIFY, REBOOT = 0x40, ENTER_UF2
};

enum result {
    OK, INVALID_COMMAND, INVALID_MASK, INVALID_VOLTAGE, DAC_OFFLINE, DAC_READBACK,
    TARGET_ABSENT, ORIENTATION_UNKNOWN, BUSY, TIMEOUT, SIGNAL_FAULT, FLASH_ERROR
};

// RP2350 and the test host use little-endian byte order.
typedef struct {
    uint8_t version, opcode, sequence, mask, flags, status;
    uint16_t length;
    uint8_t data[56];
} Report;
_Static_assert(sizeof(Report) == 64, "HID size");

typedef struct __attribute__((packed)) {
    uint16_t requested_mv, code, nominal_mv, eeprom, startup;
    uint8_t ready, fault, power_down, eeprom_pd;
    uint16_t reference_mv, measured_mv;
} Voltage;

void board_init_safe(void);
void dac_fast_bus(void);
bool dac_read(uint8_t bytes[5]);
bool dac_write(uint16_t code);
uint16_t board_inputs(void);
uint64_t now_us(void);

void dock_init(void);
void dock_task(void);
void dock_release(void);
void dock_command(const Report *req, Report *reply);
void usb_task(void);
extern uint8_t reboot_request;

enum { SAMPLES = 4096, MAX_FRAMES = 3 };
typedef struct {
    uint16_t word, ms;
} Frame;

void wave_start(const Frame *frames, unsigned count, uint16_t end_levels);
const uint16_t *wave_samples(void);
void board_release(void);
void led_rgb(uint8_t red, uint8_t green, uint8_t blue);

extern Voltage vio;
void vio_init(void);
void vio_task(void);
uint8_t verify_dac(void);
uint8_t set_voltage(uint16_t mv);
uint8_t board_directions(void);
void calibration_load(void);
bool calibration_save(uint16_t nominal, uint16_t measured);

extern uint8_t wire_slot;
void wire_init(void);
void wire_task(void);
void wire_off(void);
void wire_arm(uint8_t mask, bool reversed);
