#include "hardware/pio.h"
#include "hardware/dma.h"
#include "hardware/clocks.h"
#include "dock.pio.h"
#include "hardware/sync.h"
#include "dock.h"
#include "hardware/i2c.h"
#include "pico/stdlib.h"

#define DAC_ADDR 0x60
#define I2C_TIMEOUT_US 5000

static void pio_setup(void);
void board_init_safe(void) {
    gpio_init_mask(DOCK_SBU_MASK | DOCK_DIR_MASK);
    for (unsigned pin = 0; pin < 16; pin++)
        gpio_disable_pulls(pin);
    gpio_clr_mask(DOCK_DIR_MASK);
    gpio_set_dir_out_masked(DOCK_DIR_MASK);

    i2c_init(i2c1, 100000);
    gpio_set_function(DOCK_SDA, GPIO_FUNC_I2C);
    gpio_set_function(DOCK_SCL, GPIO_FUNC_I2C);
    gpio_disable_pulls(DOCK_SDA);
    gpio_disable_pulls(DOCK_SCL);
    pio_setup();
}

void dac_fast_bus(void) { i2c_set_baudrate(i2c1, 400000); }

bool dac_read(uint8_t bytes[5]) {
    return i2c_read_timeout_us(i2c1, DAC_ADDR, bytes, 5, false, I2C_TIMEOUT_US) == 5;
}

bool dac_write(uint16_t code) {
    if (code > 4095) return false;
    // C2:C1=00, PD=00. No EEPROM writes.
    uint8_t bytes[] = {code >> 8, code & 255};
    return i2c_write_timeout_us(i2c1, DAC_ADDR, bytes, 2, false, I2C_TIMEOUT_US) == 2;
}

uint16_t board_inputs(void) { return gpio_get_all() & DOCK_SBU_MASK; }
uint64_t now_us(void) { return time_us_64(); }


static uint wave_offset, channel;
static uint16_t samples[SAMPLES] __attribute__((aligned(4)));

void board_release(void) {
    // SIO always has DIR=0, data OE=0. Disconnect data before changing DIR.
    uint32_t irq = save_and_disable_interrupts();
    pio_sm_set_enabled(pio0, 0, false);
    if (board_directions() && !wire_slot)
        pio_sm_exec(pio0, 0, pio_encode_mov_not(pio_pins, pio_null));
    for (uint pin = 0; pin < 16; pin++) gpio_set_function(pin, GPIO_FUNC_SIO);
    gpio_set_function(28, GPIO_FUNC_SIO);
    gpio_set_function(29, GPIO_FUNC_SIO);
    restore_interrupts(irq);
    dma_channel_abort(channel);
}

static void pio_setup(void) {
    channel = dma_claim_unused_channel(true);
    pio_sm_claim(pio0, 0);
    wave_offset = pio_add_program(pio0, &wave_program);

    pio_sm_claim(pio1, 0);
    uint offset = pio_add_program(pio1, &rgb_program);
    pio_sm_config cfg = rgb_program_get_default_config(offset);
    sm_config_set_sideset_pins(&cfg, DOCK_LED);
    sm_config_set_out_shift(&cfg, false, true, 24);
    sm_config_set_clkdiv(&cfg, clock_get_hz(clk_sys) / 8000000.0f);
    pio_gpio_init(pio1, DOCK_LED);
    pio_sm_set_consecutive_pindirs(pio1, 0, DOCK_LED, 1, true);
    pio_sm_init(pio1, 0, offset, &cfg);
    pio_sm_set_enabled(pio1, 0, true);
}

void led_rgb(uint8_t red, uint8_t green, uint8_t blue) {
    pio_sm_put(pio1, 0, ((uint32_t)green << 24) | ((uint32_t)red << 16) | ((uint32_t)blue << 8));
}

void wave_start(const Frame *frames, unsigned count, uint16_t end_levels) {
    pio_sm_config cfg = wave_program_get_default_config(wave_offset);
    sm_config_set_out_pins(&cfg, 0, 16);
    sm_config_set_in_pins(&cfg, 0);
    sm_config_set_set_pins(&cfg, 28, 2);
    sm_config_set_out_shift(&cfg, true, false, 32);
    sm_config_set_in_shift(&cfg, true, true, 32);
    sm_config_set_clkdiv(&cfg, clock_get_hz(clk_sys) / 4000000.0f);
    pio_sm_init(pio0, 0, wave_offset, &cfg);
    pio_sm_set_pins_with_mask(pio0, 0, 0, DOCK_DIR_MASK);
    pio_sm_set_pindirs_with_mask(pio0, 0, DOCK_DIR_MASK, DOCK_DIR_MASK | DOCK_SBU_MASK);
    for (unsigned i = 0; i < 16; i++) pio_gpio_init(pio0, i);
    pio_gpio_init(pio0, 28);
    pio_gpio_init(pio0, 29);

    dma_channel_config dma = dma_channel_get_default_config(channel);
    channel_config_set_read_increment(&dma, false);
    channel_config_set_write_increment(&dma, true);
    channel_config_set_dreq(&dma, pio_get_dreq(pio0, 0, false));
    dma_channel_configure(channel, &dma, samples, &pio0->rxf[0], SAMPLES / 2, true);
    pio_sm_put(pio0, 0, ((uint32_t)end_levels << 16) | (count - 1));
    // Four FIFO entries. Never stall between frames waiting for the CPU.
    for (unsigned i = 0; i < count; i++) {
        uint32_t ticks = frames[i].ms * 250u;
        pio_sm_put(pio0, 0, ((ticks - 1) << 16) | frames[i].word);
    }
    pio_sm_set_enabled(pio0, 0, true);
}

const uint16_t *wave_samples(void) {
    if (dma_channel_is_busy(channel)) return NULL;
    __compiler_memory_barrier();
    return samples;
}
uint8_t board_directions(void) { return (gpio_get_all() >> 28) & 3; }
