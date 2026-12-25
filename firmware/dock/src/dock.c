#include "dock.h"
#include <string.h>

typedef struct __attribute__((packed)) {
    uint8_t present, known, reversed, busy, reset, isp, sbu1, sbu2, dir1, dir2;
    uint16_t dac, nominal_mv;
    uint32_t uptime_ms, errors;
} Status;

static Status state;
static uint16_t candidate, stable;
static uint64_t changed[8], next_sample, deadline, identify_end;
static uint8_t color[3] = {0, 6, 1};
static Report last;
static uint8_t result;
static uint8_t default_mask, uncertain;
static uint16_t rise[16];
uint8_t reboot_request;

static uint16_t word(const uint8_t *p) { return p[0] | (p[1] << 8); }
static uint16_t pair(uint8_t mask) { return mask | (mask << 8); }

static uint16_t encode(uint8_t reset, uint8_t isp) {
    uint8_t swap = (reset ^ isp) & state.reversed;
    return (uint16_t)~((reset ^ swap) | ((isp ^ swap) << 8));
}

static void sample(uint64_t now) {
    uint16_t raw = board_inputs();
    for (unsigned i = 0; i < 8; i++) {
        uint8_t bit = 1u << i;
        uint16_t pins = pair(bit);
        if ((raw ^ candidate) & pins) changed[i] = now;
        if (now - changed[i] >= 30000)
            stable = (stable & ~pins) | (raw & pins);
    }
    candidate = raw;
    state.present = stable & (stable >> 8);
    uint8_t valid = state.present & raw & (raw >> 8);
    state.reversed &= valid;
    for (unsigned i = 0; i < 8; ++i)
        if (!(valid & (1u << i))) rise[i] = rise[i+8] = UINT16_MAX;
    // The production insertion convention is passive. A failed explicit
    // test cannot silently revert to the default on the next sample.
    uncertain &= stable | (stable >> 8);
    valid &= ~uncertain;
    default_mask = (default_mask | ~state.known) & valid;
    state.known = valid;
}

// First run of eight consecutive high samples. Reject missing or ambiguous pairs.
static void classify(const uint16_t *samples) {
    uint16_t fast = word(last.data + 8), slow = word(last.data + 10);
    uint16_t waiting = pair(last.mask);
    uint8_t high[16] = {0};
    for (unsigned t = 0; t < SAMPLES && waiting; t++) {
        for (uint16_t bits = waiting; bits; bits &= bits - 1) {
            unsigned i = __builtin_ctz(bits);
            if (!(samples[t] & (1u << i))) high[i] = 0;
            else if (++high[i] == 8) {
                rise[i] = t - 7;
                waiting &= ~(1u << i);
            }
        }
    }
    for (unsigned i = 0; i < 8; i++) {
        uint8_t bit = 1u << i;
        if (!(last.mask & bit) || (waiting & pair(bit))) continue;
        uint16_t a = rise[i], b = rise[i + 8];
        if (a <= fast && b >= slow) state.reversed |= bit;
        else if (b > fast || a < slow) continue;
        state.known |= bit;
    }
}

static void finish(uint8_t outcome) {
    board_release();
    if (outcome != OK) {
        state.errors |= 1u << outcome;
        if (outcome != ORIENTATION_UNKNOWN) {
            state.known &= ~state.busy;
            state.reversed &= state.known;
        }
    }
    if (last.opcode == DETECT_ORIENTATION)
        uncertain = (uncertain & ~last.mask) | (last.mask & ~state.known);
    state.busy = 0;
    result = outcome;
    next_sample = now_us() + 5000;
}

void dock_release(void) {
    wire_off();
    if (state.busy) finish(TIMEOUT);
}

void dock_init(void) {
    vio_init();
    wire_init();
    memset(rise, 0xff, sizeof rise);
    next_sample = now_us() + 10000;
    led_rgb(vio.fault ? 12 : 0, vio.fault ? 0 : 6, vio.fault ? 0 : 1);
}

void dock_task(void) {
    uint64_t now = now_us();
    vio_task();
    wire_task();
    if (wire_slot) return;
    if (state.busy) {
        const uint16_t *samples = wave_samples();
        if (now >= deadline) finish(TIMEOUT);
        else if (samples) {
            if (last.opcode == DETECT_ORIENTATION) classify(samples);
            if ((samples[SAMPLES - 1] & pair(last.mask)) != pair(last.mask))
                finish(SIGNAL_FAULT);
            else if ((state.known & last.mask) != last.mask)
                finish(ORIENTATION_UNKNOWN);
            else finish(OK);
        }
    } else if (now >= next_sample) {
        sample(now);
        next_sample = now + 1000;
    }
    if (identify_end) {
        static int phase = -1;
        if (now >= identify_end) {
            led_rgb(color[0], color[1], color[2]);
            identify_end = 0;
            phase = -1;
        } else if (phase != (int)((now / 150000) & 1)) {
            phase = (now / 150000) & 1;
            led_rgb(0, 0, phase ? 48 : 0);
        }
    }
}

static uint8_t targets(uint8_t mask) {
    if (!mask) return INVALID_MASK;
    if (state.busy || reboot_request || !vio.ready) return vio.fault ? vio.fault : BUSY;
    if ((state.present & mask) != mask) return TARGET_ABSENT;
    uint16_t raw = board_inputs();
    if (raw != stable || (uint8_t)raw != (raw >> 8)) return SIGNAL_FAULT;
    return OK;
}

static uint8_t start(const Report *r) {
    bool detect = r->opcode == DETECT_ORIENTATION;
    if (r->length < 9 || (detect ? r->length != 12 : (r->length - 6) % 3))
        return INVALID_COMMAND;
    unsigned count = detect ? 1 : (r->length - 6) / 3;
    if (count > MAX_FRAMES) return INVALID_COMMAND;
    if (last.opcode && !memcmp(r, &last, 8u + r->length)) return OK;
    uint8_t err = targets(r->mask);
    if (err) return err;
    if (word(r->data + 4) != vio.requested_mv) return INVALID_VOLTAGE;
    if (!detect && (state.known & r->mask) != r->mask) return ORIENTATION_UNKNOWN;
    if (detect && (word(r->data + 8) >= word(r->data + 10) ||
                   word(r->data + 10) >= SAMPLES)) return INVALID_COMMAND;

    Frame frames[MAX_FRAMES];
    unsigned total = 0;
    for (unsigned i = 0; i < count; i++) {
        const uint8_t *p = r->data + 6 + 3 * i;
        unsigned asserted = detect ? 3 : p[0];
        uint16_t ms = word(detect ? p : p + 1);
        if (!ms || ms > 250 || asserted > 3) return INVALID_COMMAND;
        frames[i] = (Frame){encode(asserted & 1 ? r->mask : 0,
                                   asserted & 2 ? r->mask : 0), ms};
        total += ms;
    }
    if (verify_dac()) return vio.fault;
    if (detect) {
        default_mask &= ~r->mask;
        state.known &= ~r->mask;
        state.reversed &= ~r->mask;
        for (unsigned i = 0; i < 16; i++)
            if (pair(r->mask) & (1u << i)) rise[i] = UINT16_MAX;
    }
    last = *r;
    result = BUSY;
    state.busy = r->mask;
    deadline = now_us() + total * 1000u + 30000;
    wave_start(frames, count, detect ? frames[0].word : UINT16_MAX);
    return OK;
}

static void payload(Report *reply, const void *data, size_t length) {
    memcpy(reply->data, data, length);
    reply->length = length;
}

static uint8_t execute(const Report *r, Report *out) {
    if (r->version != 1 || r->length > sizeof r->data || r->flags || r->status)
        return INVALID_COMMAND;
    if (reboot_request) return BUSY;
    if (wire_slot && r->opcode != GET_STATUS && r->opcode != RELEASE &&
        r->opcode != GET_INFO && r->opcode != ENTER_UF2 && r->opcode != REBOOT) return BUSY;
    if (r->opcode == ARM_SWD) {
        if (!r->mask || (r->mask & (r->mask - 1))) return INVALID_MASK;
        if (r->length != 2) return INVALID_COMMAND;
        if (state.busy || !vio.ready) return BUSY;
        if (word(r->data) != vio.requested_mv) return INVALID_VOLTAGE;
        if (verify_dac()) return vio.fault;
        // SWD profile: SWDIO pulled high, SWCLK low. Only one occupied port.
        if (stable != board_inputs() || (stable != r->mask && stable != (r->mask << 8)))
            return SIGNAL_FAULT;
        wire_arm(r->mask, stable == r->mask);
        return OK;
    }
    if (r->opcode >= RESET && r->opcode <= DETECT_ORIENTATION) return start(r);
    if (r->opcode == SET_ORIENTATION) {
        if (r->length != 1 || (r->data[0] & ~r->mask)) return INVALID_COMMAND;
        uint8_t err = targets(r->mask);
        if (err) return err;
        default_mask &= ~r->mask;
        uncertain &= ~r->mask;
        state.known |= r->mask;
        state.reversed = (state.reversed & ~r->mask) | r->data[0];
        return OK;
    }
    if (r->mask) return INVALID_MASK;
    unsigned len = (r->opcode == SET_VIO || r->opcode == RECORD_TP1) ? 2 :
                   r->opcode == SET_LED ? 3 : 0;
    if (r->length != len) return INVALID_COMMAND;
    uint16_t pins = board_inputs();
    switch (r->opcode) {
    case GET_INFO: {
        const uint8_t info[] = {1, 0, 1, 3, 8, MAX_FRAMES, 0x0f};
        payload(out, info, sizeof info);
        break;
    }
    case GET_STATUS: {
        state.sbu1 = pins;
        state.sbu2 = pins >> 8;
        uint8_t dirs = board_directions();
        state.dir1 = dirs & 1;
        state.dir2 = dirs >> 1;
        uint16_t asserted = (state.busy && dirs == 3) ? encode(state.sbu1, state.sbu2) : 0;
        state.reset = asserted;
        state.isp = asserted >> 8;
        state.uptime_ms = now_us() / 1000;
        state.dac = vio.code;
        state.nominal_mv = vio.nominal_mv;
        if (vio.fault) state.errors |= 1u << vio.fault;
        payload(out, &state, sizeof state);
        out->data[out->length++] = wire_slot;
        out->data[out->length++] = default_mask & state.known;
        break;
    }
    case GET_SIGNALS: payload(out, &pins, 2); break;
    case GET_PRESENT: payload(out, &state.present, 1); break;
    case GET_ORIENTATION:
        payload(out, &state.known, 2);
        memcpy(out->data + 2, rise, sizeof rise);
        out->length += sizeof rise;
        break;
    case GET_RESULT:
        payload(out, last.data, 4);
        out->data[4] = result;
        out->length++;
        break;
    case RELEASE: dock_release(); break;
    case GET_VIO:
        if (!state.busy) verify_dac();
        payload(out, &vio, sizeof vio);
        break;
    case SET_VIO:
        if (state.busy) return BUSY;
        return set_voltage(word(r->data));
    case RECORD_TP1: {
        if (state.busy || !vio.ready) return BUSY;
        if (verify_dac()) return vio.fault;
        uint16_t measured = word(r->data);
        if (measured + 100 < vio.nominal_mv || measured > vio.nominal_mv + 100)
            return INVALID_VOLTAGE;
        if (!calibration_save(vio.nominal_mv, measured)) return FLASH_ERROR;
        calibration_load();
        break;
    }
    case SET_LED:
        memcpy(color, r->data, 3);
        identify_end = 0;
        led_rgb(color[0], color[1], color[2]);
        break;
    case IDENTIFY: identify_end = now_us() + 3000000; break;
    case REBOOT:
    case ENTER_UF2:
        dock_release();
        reboot_request = r->opcode;
        break;
    default: return INVALID_COMMAND;
    }
    return OK;
}

void dock_command(const Report *req, Report *reply) {
    *reply = (Report){.version = 1, .opcode = req->opcode,
                      .sequence = req->sequence, .mask = req->mask};
    reply->status = execute(req, reply);
}
