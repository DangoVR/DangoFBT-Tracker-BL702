/*
 * Entry into boot2's UF2 drive (firmware/boot2/main.c). The app leaves a request in HBN_RSV0 and resets:
 *   ZC_BOOT2_UF2       "UF2\0": explicit, the drive stays open while a USB host is present;
 *   ZC_BOOT2_USB(s)    "USB" + s seconds (0 = 20 s, boot2 caps it at 25 s): timed window, then the app.
 * SW0 tapped twice within ZC_UF2_TAP_WINDOW_MS after the host configures USB is an explicit entry.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define ZC_BOOT2_UF2         0x00324655u
#define ZC_BOOT2_USB(s)      (0x00425355u | ((uint32_t)(s) << 24))
#define ZC_UF2_TAP_WINDOW_MS 3000

/* A finished SW0 group, using its first and last release times. */
static inline bool zc_uf2_tap_qualifies(int64_t configured_ms, int presses, int64_t first_ms, int64_t last_ms)
{
    return presses == 2 && configured_ms >= 0 && first_ms >= configured_ms &&
           last_ms > first_ms && last_ms - configured_ms <= ZC_UF2_TAP_WINDOW_MS;
}

void zc_reboot_to_boot2(uint32_t flag);
/* Reboots into the UF2 drive when the group qualifies; returns otherwise. */
void zc_uf2_button_group(int presses, int64_t first_ms, int64_t last_ms);
