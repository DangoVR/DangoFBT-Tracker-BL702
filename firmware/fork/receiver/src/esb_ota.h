/*
	SlimeVR Code is placed under the MIT license
	Copyright (c) 2025 SlimeVR Contributors

	Permission is hereby granted, free of charge, to any person obtaining a copy
	of this software and associated documentation files (the "Software"), to deal
	in the Software without restriction, including without limitation the rights
	to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
	copies of the Software, and to permit persons to whom the Software is
	furnished to do so, subject to the following conditions:

	The above copyright notice and this permission notice shall be included in
	all copies or substantial portions of the Software.

	THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
	IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
	FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
	AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
	LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
	OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
	THE SOFTWARE.
*/
#ifndef SLIMENRF_ESB_OTA_RECEIVER_H
#define SLIMENRF_ESB_OTA_RECEIVER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

struct esb_payload;

/* Upstream esb_ota.py HID protocol (reports 0xF0..0xF7, OTA protocol 1),
 * relayed to one tracker at a time over the v2 radio (zc_wire.h). */
bool esb_ota_relay_enable(bool enable);
bool esb_ota_relay_is_active(void);
bool esb_ota_relay_is_target(uint8_t tracker_id);
void esb_ota_forget_tracker(uint8_t tracker_id);
void esb_ota_relay_console_cmd(uint8_t tracker_id, const char *cmd);
/* DATA may come straight from the USB callback; the other reports from a thread. */
void esb_ota_relay_process_hid(const uint8_t *data, size_t len);
void esb_ota_relay_tick(void); /* periodic task, including when USB is absent */

/* Radio callback. rx NULL: the tracker's PING, answered with QUERY, BEGIN or
 * ABORT instead of the PONG. rx STATUS: a RAM worker pull. */
void esb_ota_relay_fill_ack(uint8_t tracker_id, uint32_t pipe_id,
                            struct esb_payload *ack_payload, bool *has_ack,
                            const uint8_t *rx_data, uint8_t rx_len);
/* Deferred RX task: tracker STATUS and FW_INFO chunks, forwarded to the host. */
void esb_ota_relay_process_tracker_packet(const uint8_t *data, size_t len);

#endif
