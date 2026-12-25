#include "dock.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint64_t clock_us;
static uint16_t pins, samples[SAMPLES], dac = 2048, end_levels;
static unsigned starts, releases;
static Frame captured[MAX_FRAMES];
static bool complete, offline, mismatch;
uint8_t wire_slot;

uint64_t now_us(void) { return clock_us; }
uint16_t board_inputs(void) { return pins; }
uint8_t board_directions(void) { return starts == releases ? 0 : 3; }
void board_release(void) { releases++; }
void led_rgb(uint8_t r, uint8_t g, uint8_t b) { (void)r; (void)g; (void)b; }
bool dac_write(uint16_t code) { dac = code; return !offline; }
void dac_fast_bus(void) {}
bool dac_read(uint8_t b[5]) {
    uint16_t v = dac ^ mismatch;
    uint8_t bytes[] = {0x80, v >> 4, v << 4, 8, 0};
    memcpy(b, bytes, 5);
    return !offline;
}
void calibration_load(void) {}
bool calibration_save(uint16_t nominal, uint16_t measured) { return measured >= nominal; }
void wire_init(void) {}
void wire_task(void) {}
void wire_off(void) { wire_slot = 0; }
void wire_arm(uint8_t mask, bool reversed) {
    assert(reversed == (pins == mask));
    wire_slot = mask;
}
void wave_start(const Frame *frames, unsigned count, uint16_t end) {
    starts++;
    complete = false;
    end_levels = end;
    memcpy(captured, frames, count * sizeof *frames);
}
const uint16_t *wave_samples(void) { return complete ? samples : NULL; }

static void tick(unsigned us) { clock_us += us; dock_task(); }
static Report request(Report r, unsigned status) {
    Report reply;
    dock_command(&r, &reply);
    assert(reply.status == status && reply.sequence == r.sequence && reply.opcode == r.opcode);
    return reply;
}
static Report get(uint8_t op) { return request((Report){.version=1, .opcode=op}, OK); }
static void settle(uint16_t levels) { pins = levels; tick(5000); tick(31000); }

int main(void) {
    dock_init();
    assert(dac == 733 && !vio.ready && vio.eeprom == 2048);
    tick(10000);
    assert(vio.ready);
    Report detect = {.version=1, .opcode=DETECT_ORIENTATION, .mask=255,
                     .length=12, .data={1,0,0,0,140,10,10,0,100,0,250,0}};
    Report isp = {.version=1, .opcode=ENTER_ISP, .mask=255,
                  .length=15, .data={2,0,0,0,140,10,1,10,0,3,10,0,2,50,0}};
    request(detect, TARGET_ABSENT);
    pins = 0xffff;
    tick(2000);
    tick(29000);
    assert(get(GET_PRESENT).data[0] == 0);
    tick(1000);
    assert(get(GET_PRESENT).data[0] == 255);
    assert(starts == 0);
    assert(get(GET_STATUS).data[23] == 0xff);
    assert(get(GET_ORIENTATION).data[1] == 0 && starts == 0);
    Report reverse = {.version=1, .opcode=SET_ORIENTATION, .mask=0xaa, .length=1, .data={0xaa}};
    request(reverse, OK);
    assert(get(GET_STATUS).data[23] == 0x55 && starts == 0);
    request(detect, OK);
    request(isp, BUSY);
    request(detect, OK);
    assert(starts == 1 && captured[0].word == 0 && end_levels == 0);
    for (int i = 0; i < SAMPLES; i++)
        samples[i] = i < 6 ? 0 : i < 530 ? 0x55aa : 0xffff;
    complete = true;
    tick(15000);
    Report orientation = get(GET_ORIENTATION);
    assert(orientation.data[0] == 255 && orientation.data[1] == 0xaa);
    request(detect, OK);
    assert(starts == 1 && releases == 1);
    for (unsigned m = 1; m <= 255; m++) {
        isp.mask = m;
        request(isp, OK);
        unsigned previous = starts;
        request(isp, OK);
        assert(starts == previous);
        assert(captured[0].word == (0xffffu ^ ((m & 0xaa) << 8) ^ (m & 0x55)));
        assert(captured[1].word == (0xffffu ^ (m << 8) ^ m));
        assert(captured[2].word == (0xffffu ^ ((m & 0x55) << 8) ^ (m & 0xaa)));
        assert(captured[2].ms == 50 && end_levels == 0xffff);
        complete = true;
        tick(75000);
        assert(get(GET_RESULT).data[4] == OK && starts == releases);
    }
    pins = 0xfffe;
    tick(6000);
    assert(get(GET_ORIENTATION).data[0] == 254);
    isp.mask = 2;
    request(isp, SIGNAL_FAULT); // fault on another member of the shared bank
    settle(0xffff);
    settle(0xfffd);
    settle(0xffff);
    assert(get(GET_ORIENTATION).data[1] == 0xa8);
    assert(get(GET_STATUS).data[23] == 3);
    detect.mask = 1;
    request(detect, OK);
    memset(samples, 255, sizeof samples);
    complete = true;
    tick(15000);
    assert(get(GET_RESULT).data[4] == ORIENTATION_UNKNOWN);
    tick(10000);
    assert(get(GET_ORIENTATION).data[0] == 254);
    isp.mask = 1;
    request(isp, ORIENTATION_UNKNOWN);
    settle(0xfefe);
    settle(0xffff);
    assert(get(GET_STATUS).data[23] == 3);
    isp.mask = 2;
    request(isp, OK);
    tick(120000);
    assert(get(GET_RESULT).data[4] == TIMEOUT && releases == starts);
    isp.mask = 4;
    request(isp, OK);
    dock_release();
    assert(starts == releases);
    isp.mask = 0;
    request(isp, INVALID_MASK);
    detect.length = 57;
    request(detect, INVALID_COMMAND);
    assert(set_voltage(3001) == INVALID_VOLTAGE && dac == 733);
    mismatch = true;
    assert(set_voltage(2700) == DAC_READBACK && !vio.ready);
    mismatch = false;
    offline = true;
    assert(set_voltage(2700) == DAC_OFFLINE && !vio.ready);
    offline = false;
    assert(set_voltage(2700) == OK);
    tick(11000);
    Report arm = {.version=1, .opcode=ARM_SWD, .mask=2, .length=2, .data={140,10}};
    request(arm, SIGNAL_FAULT);
    settle(2);
    request(arm, OK);
    request(isp, BUSY);
    get(RELEASE);
    settle(2 << 8);
    request(arm, OK);
    get(RELEASE);
    puts("Dock tests passed (255 masks, passive default, explicit RC, faults, retry, release, SWD gate)");
}
