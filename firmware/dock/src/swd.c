#include "dock.h"
#include "DAP_config.h"
#include "DAP.h"
#include "dock.pio.h"
#include "hardware/clocks.h"
#include "hardware/pio.h"
#include "tusb.h"
#include <string.h>

#define LEASE_US 5000000u
static unsigned offset, dio, clk;
static uint64_t expires, packet_limit;
static uint32_t frequency;
static bool connected, high;
uint8_t wire_slot;

void wire_init(void) {
    pio_sm_claim(pio2, 0);
    offset = pio_add_program(pio2, &serial_wire_program);
    DAP_Setup();
}

void wire_arm(uint8_t mask, bool reversed) {
    wire_slot = mask;
    unsigned slot = __builtin_ctz(mask);
    dio = slot + (reversed ? 0 : 8);
    clk = slot + (reversed ? 8 : 0);
    frequency = DAP_DEFAULT_SWJ_CLOCK;
    expires = now_us() + LEASE_US;
    DAP_Setup();
}

void wire_off(void) {
    if (connected) {
        board_release();
        pio_sm_set_enabled(pio2, 0, false);
    }
    wire_slot = 0;
    connected = false;
    DAP_Data.debug_port = 0;
}

void wire_task(void) {
    if (wire_slot && now_us() >= expires) wire_off();
}

void wire_connect(void) {
    if (connected) return;
    pio_sm_config cfg = serial_wire_program_get_default_config(offset);
    sm_config_set_sideset_pins(&cfg, clk);
    sm_config_set_set_pins(&cfg, dio, 1);
    sm_config_set_in_pins(&cfg, dio);
    sm_config_set_out_pins(&cfg, 0, 32);
    sm_config_set_in_shift(&cfg, true, false, 32);
    sm_config_set_out_shift(&cfg, true, false, 32);
    sm_config_set_clkdiv(&cfg, clock_get_hz(clk_sys) / (6.0f * frequency));
    pio_sm_init(pio2, 0, offset, &cfg);
    pio_sm_set_pins_with_mask(pio2, 0, DOCK_SBU_MASK, DOCK_SBU_MASK | DOCK_DIR_MASK);
    pio_sm_set_pindirs_with_mask(pio2, 0, DOCK_DIR_MASK, DOCK_DIR_MASK | DOCK_SBU_MASK);
    for (unsigned pin = 0; pin < 16; pin++) pio_gpio_init(pio2, pin);
    pio_gpio_init(pio2, 28);
    pio_gpio_init(pio2, 29);
    high = true;
    connected = true;
    pio_sm_set_enabled(pio2, 0, true);
}

// One TX or RX run, LSB first. The clock bank always drives; all eight
// members of the data bank change direction together. Inactive taps stay high.
static uint32_t shift(bool drive, unsigned bits, uint32_t data) {
    uint32_t oe = DOCK_DIR_MASK | (drive ? DOCK_SBU_MASK : (0xffu << (clk & 8)));
    uint32_t dirs = drive ? DOCK_DIR_MASK : (1u << (28 + clk / 8));
    uint32_t levels = dirs | (DOCK_SBU_MASK ^ (high ? 0 : 1u << dio));
    pio_sm_put(pio2, 0, oe);
    pio_sm_put(pio2, 0, levels);
    pio_sm_put(pio2, 0, (bits - 1) | (drive ? 32 : 0));
    if (drive) pio_sm_put(pio2, 0, data);
    high = !drive || ((data >> (bits - 1)) & 1);
    return pio_sm_get_blocking(pio2, 0) >> (32 - bits);
}

static void bits_io(unsigned bits, const uint8_t *tx, uint8_t *rx) {
    for (unsigned i = 0; bits; i += 4) {
        unsigned n = bits > 32 ? 32 : bits;
        uint32_t word = 0;
        if (tx) memcpy(&word, tx + i, (n + 7) / 8);
        word = shift(tx != NULL, n, word);
        if (rx) memcpy(rx + i, &word, (n + 7) / 8);
        bits -= n;
    }
}

void SWJ_Sequence(uint32_t count, const uint8_t *data) { bits_io(count, data, NULL); }

void SWD_Sequence(uint32_t info, const uint8_t *tx, uint8_t *rx) {
    unsigned n = info & SWD_SEQUENCE_CLK;
    bool read = info & SWD_SEQUENCE_DIN;
    bits_io(n ? n : 64, read ? NULL : tx, read ? rx : NULL);
}

uint8_t SWD_Transfer(uint32_t req, uint32_t *data) {
    if (now_us() >= packet_limit) {
        DAP_TransferAbort = 1;
        return DAP_TRANSFER_ERROR;
    }
    unsigned turn = DAP_Data.swd_conf.turnaround;
    bool read = req & DAP_TRANSFER_RnW;
    uint32_t header = req & 15;
    shift(true, 8, 0x81 | (header << 1) | (__builtin_parity(header) << 5));
    uint8_t ack = shift(false, turn + 3, 0) >> turn;
    bool ok = ack == DAP_TRANSFER_OK;
    bool retry = ack == DAP_TRANSFER_WAIT || ack == DAP_TRANSFER_FAULT;
    bool phase = ok || DAP_Data.swd_conf.data_phase;
    if ((phase && read) || (!ok && !retry)) {
        uint32_t value = shift(false, 32, 0);
        unsigned parity = shift(false, turn + 1, 0) & 1;
        if (ok && data) *data = value;
        if (!ok && !retry) return DAP_TRANSFER_ERROR;
        if (ok && parity != (unsigned)__builtin_parity(value)) return DAP_TRANSFER_ERROR;
    } else {
        shift(false, turn, 0);
        if (phase && !read) {
            uint32_t value = ok && data ? *data : 0;
            shift(true, 32, value);
            shift(true, 1, __builtin_parity(value));
        }
    }
    if (ok) {
        unsigned idle = DAP_Data.transfer.idle_cycles;
        while (idle) {
            unsigned n = idle > 32 ? 32 : idle;
            shift(true, n, 0);
            idle -= n;
        }
    }
    return ack;
}

// The upstream single-command decoder assumes a well-formed packet. Bound
// both sides before dispatch. Atomic command lists and timestamps are off.
static bool valid(const uint8_t *q, unsigned size) {
    unsigned in = 0, out = 0;
    switch (q[0]) {
    case ID_DAP_Info: case ID_DAP_Connect: case ID_DAP_SWD_Configure:
        return size >= 2;
    case ID_DAP_HostStatus: return size >= 3;
    case ID_DAP_Disconnect: case ID_DAP_ResetTarget: return true;
    case ID_DAP_TransferConfigure: case ID_DAP_WriteABORT: return size >= 6;
    case ID_DAP_SWJ_Clock: return size >= 5;
    case ID_DAP_SWJ_Pins: return size >= 7;
    case ID_DAP_SWJ_Sequence:
        return size >= 2u + (q[1] ? (q[1] + 7u) / 8 : 32);
    case ID_DAP_TransferBlock: {
        unsigned count = q[2] | (q[3] << 8);
        return size >= 5 && count && count <= 15 &&
               ((q[4] & DAP_TRANSFER_RnW) || 5 + count * 4 <= size);
    }
    case ID_DAP_Transfer:
        in = out = 3;
        for (unsigned i = 0; i < q[2]; i++) {
            if (in >= size) return false;
            uint8_t t = q[in++];
            if (t & DAP_TRANSFER_TIMESTAMP) return false;
            if (!(t & DAP_TRANSFER_RnW) || (t & DAP_TRANSFER_MATCH_VALUE)) in += 4;
            else out += 4;
        }
        break;
    case ID_DAP_SWD_Sequence:
        in = out = 2;
        for (unsigned i = 0; i < q[1]; i++) {
            if (in >= size) return false;
            uint8_t t = q[in++];
            unsigned bytes = t & 63 ? ((t & 63) + 7) / 8 : 8;
            if (t & SWD_SEQUENCE_DIN) out += bytes;
            else in += bytes;
        }
        break;
    default: return false;
    }
    return in <= size && out <= DAP_PACKET_SIZE;
}

static unsigned dispatch(uint8_t *q, unsigned length, uint8_t *reply) {
    reply[0] = q[0];
    reply[1] = DAP_ERROR;
    if (!valid(q, length)) return 2;
    wire_task();
    if (q[0] == ID_DAP_Connect) {
        if (!wire_slot || (!connected && (board_inputs() != (1u << dio) || verify_dac()))) {
            reply[1] = DAP_PORT_DISABLED;
            return 2;
        }
    } else if (q[0] != ID_DAP_Info && q[0] != ID_DAP_HostStatus &&
               q[0] != ID_DAP_Disconnect && q[0] != ID_DAP_SWJ_Clock && !connected) {
        return 2;
    }
    if (q[0] != ID_DAP_Info) expires = now_us() + LEASE_US;
    if (q[0] == ID_DAP_SWJ_Clock) {
        uint32_t hz;
        memcpy(&hz, q + 1, 4);
        if (!hz) return 2;
        frequency = hz < 10000 ? 10000 : hz > 1000000 ? 1000000 : hz;
        if (connected) pio_sm_set_clkdiv(pio2, 0, clock_get_hz(clk_sys) / (6.0f * frequency));
    }
    if (q[0] == ID_DAP_SWJ_Pins) {
        // No physical nRESET or TRST. Only the selected two signals exist.
        uint32_t mask = ((q[2] & 1u) << clk) | (((q[2] >> 1) & 1u) << dio);
        uint32_t pins = ((q[1] & 1u) << clk) | (((q[1] >> 1) & 1u) << dio);
        if (mask) {
            pio_sm_set_enabled(pio2, 0, false);
            pio_sm_set_pins_with_mask(pio2, 0, pins, mask);
            pio_sm_set_enabled(pio2, 0, true);
            if (q[2] & 2) high = q[1] & 2;
        }
        reply[1] = 0xa0 | gpio_get(clk) | (gpio_get(dio) << 1);
        return 2;
    }
    packet_limit = now_us() + 100000;
    unsigned n = DAP_ProcessCommand(q, reply) & 0xffff;
    if (q[0] == ID_DAP_Info && q[1] == DAP_ID_CAPABILITIES) reply[2] &= ~(1u << 4);
    return n;
}

void tud_vendor_rx_cb(uint8_t itf, const uint8_t *buffer, uint16_t length) {
    uint8_t request[DAP_PACKET_SIZE] = {0}, response[DAP_PACKET_SIZE] = {0};
    if (!length || length > sizeof request) return;
    if (tud_vendor_read(request, length) != length) return;
    unsigned n = dispatch(request, length, response);
    if (n && n <= sizeof response) {
        tud_vendor_write(response, n);
        tud_vendor_write_flush();
    }
}
