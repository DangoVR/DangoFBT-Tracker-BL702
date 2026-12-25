/* Interface between the DangoFBT applications and esb/esb_bl702.c.
 * LMAC154 handles the radio. Only the fields consumed by this port are exposed. */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <hal/nrf_radio.h>
#include <errno.h>

enum esb_evt_id { ESB_EVENT_TX_SUCCESS, ESB_EVENT_TX_FAILED, ESB_EVENT_RX_RECEIVED };
struct esb_evt {
    enum esb_evt_id evt_id;
    uint32_t tx_attempts;
};

struct esb_payload {
    uint32_t rx_ticks, tx_ref_ticks;
    /* The FIFO carries a membership generation on RX or a round trip on TX. */
    union { uint32_t rx_context; uint32_t tx_rtt_ticks; };
    bool rx_pose;
    int8_t rssi;
    uint8_t pipe, pid, noack, length;
    uint8_t data[CONFIG_ESB_MAX_PAYLOAD_LENGTH];
};

#define ESB_CREATE_PAYLOAD(channel, ...) \
    { .pipe = (channel), .length = sizeof((uint8_t[]){__VA_ARGS__}), .data = {__VA_ARGS__} }

struct esb_rx_diagnostics {
    uint32_t crc_failures, rx_fifo_full, invalid_payload_length, duplicates;
};

typedef void (*esb_event_handler)(const struct esb_evt *);
typedef void (*esb_ack_handler)(const uint8_t *body, uint8_t size, uint32_t pipe, uint32_t ticks,
                                struct esb_payload *reply, bool *ready, bool *silent);
typedef void (*esb_tx_capture_handler)(uint8_t type, uint8_t size, bool noack, uint8_t attempts,
                                       bool success, bool start);

enum esb_bitrate { ESB_BITRATE_2MBPS };
struct esb_config {
    esb_event_handler event_handler;
    esb_ack_handler ack_handler;
    esb_tx_capture_handler tx_capture_handler;
    void (*rx_metadata_handler)(struct esb_payload *);
    enum { ESB_MODE_PTX, ESB_MODE_PRX } mode;
    enum { ESB_PROTOCOL_ESB_DPL } protocol;
    enum { ESB_TXMODE_MANUAL, ESB_TXMODE_MANUAL_START } tx_mode;
    enum esb_bitrate bitrate;
    int8_t tx_output_power;
    uint16_t retransmit_count, retransmit_delay;
    bool selective_auto_ack, use_fast_ramp_up;
};
#define ESB_DEFAULT_CONFIG { .mode = ESB_MODE_PTX, .retransmit_count = 3 }

void esb_bl702_dump(void);
void esb_bl702_print_link(void);
int esb_bl702_radio_init(void);
int esb_init(const struct esb_config *config);
int esb_suspend(void);
void esb_disable(void);
bool esb_is_idle(void);
int esb_write_payload(const struct esb_payload *p);
int esb_get_rx_diagnostics(struct esb_rx_diagnostics *d);
int esb_read_rx_payload(struct esb_payload *payload);
int esb_start_tx(void);
int esb_start_rx(void);
int esb_stop_rx(void);
int esb_prx_broadcast_begin(void);
int esb_prx_broadcast_arm_event(uint32_t delay_us, uint32_t start_event);
int esb_prx_broadcast_wait(uint32_t delay_us);
int esb_flush_tx(void);
int esb_pop_tx(void);
bool esb_tx_full(void);
int esb_flush_rx(void);
int esb_set_address_length(uint8_t length);
int esb_set_base_address_0(const uint8_t *addr);
int esb_set_base_address_1(const uint8_t *addr);
int esb_set_prefixes(const uint8_t *prefixes, uint8_t num_pipes);
int esb_update_prefix(uint8_t pipe, uint8_t prefix);
int esb_enable_pipes(uint8_t enable_mask);
int esb_set_rf_channel(uint32_t channel);
int esb_get_rf_channel(uint32_t *channel);
int esb_set_tx_power(int8_t tx_output_power);
int esb_set_retransmit_delay(uint16_t delay);
int esb_set_retransmit_count(uint16_t count);
int esb_set_bitrate(enum esb_bitrate bitrate);
int esb_reuse_pid(uint8_t pipe);
