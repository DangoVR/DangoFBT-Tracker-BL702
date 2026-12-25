#include "dock.h"

Voltage vio;
static uint64_t settled;
static uint16_t expected;

static bool read_dac(void) {
    uint8_t b[5];
    if (!dac_read(b)) return false;
    vio.code = (b[1] << 4) | (b[2] >> 4);
    vio.power_down = (b[0] >> 1) & 3;
    vio.eeprom = ((b[3] & 15) << 8) | b[4];
    vio.eeprom_pd = (b[3] >> 5) & 3;
    vio.nominal_mv = (3290678 - (3300000u * (uint64_t)vio.code / 4096) + 500) / 1000;
    return (b[0] & 0x80) != 0;
}

uint8_t verify_dac(void) {
    if (!read_dac()) vio.fault = DAC_OFFLINE;
    else if (vio.power_down || vio.code != expected) vio.fault = DAC_READBACK;
    if (vio.fault) vio.ready = false;
    return vio.fault;
}

uint8_t set_voltage(uint16_t mv) {
    if (mv < 1800 || mv > 3000) return INVALID_VOLTAGE;
    vio.requested_mv = mv;
    vio.ready = false;
    expected = ((3290678ull - mv * 1000u) * 4096 + 1650000) / 3300000;
    vio.fault = DAC_OFFLINE;
    if (!dac_write(expected)) return vio.fault;
    vio.fault = OK;
    verify_dac();
    settled = now_us() + 10000;
    return vio.fault;
}

void vio_init(void) {
    calibration_load();
    vio.fault = DAC_OFFLINE;
    if (!read_dac()) return;
    vio.startup = vio.code;
    if (set_voltage(2700) == OK) {
        dac_fast_bus();
        verify_dac();
    }
}

void vio_task(void) {
    if (!vio.fault && now_us() >= settled) vio.ready = true;
}
