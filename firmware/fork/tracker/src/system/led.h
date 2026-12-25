#ifndef SLIMENRF_SYSTEM_LED
#define SLIMENRF_SYSTEM_LED

#include <stdbool.h>
#include <stdint.h>
#ifdef ZC_BOARD_BL702S
#include "zc_button_off.h"
#endif

/* BL702-PORT: the status LED (led.c) has steady signals and a few cues that only show while something is
 * in progress:
 *   normal         green blink every 10 s, on the receiver clock (linked trackers blink together)
 *   test mode      cyan blink every 10 s, on the receiver clock
 *   low battery    additional blue blink 5 s after the 10 s blink, on the receiver clock (on battery only)
 *   not connected  a cyan blink (green and blue at once) every 2 s, local clock
 * Cues: button hold / click count / exit fade, command and calibration results, calibration prompts (hold still,
 * move), work in progress (slow breathe), identify, and a fault pattern. The calls below keep the fork's names
 * so its call sites are unchanged; requests that no longer have a display are accepted and ignored. */

enum led_owner {
	LED_OWNER_IMU,
	LED_OWNER_ACC,
	LED_OWNER_MAG,
	LED_OWNER_SENS,
	LED_OWNER_TCAL,
	LED_OWNER_SENSOR,
	LED_OWNER_RADIO,
	LED_OWNER_SYSTEM,
	LED_OWNER_POWER,
	LED_OWNER_COUNT
};

enum led_semantic {
	LED_NONE,
	/* one-shot results (led_result, led_request_event) */
	LED_INPUT_ACK,
	LED_ACCEPTED,
	LED_STAGE_ACK,
	LED_CANCELLED,
	LED_SUCCESS,
	LED_REJECTED,
	LED_FAILED,
	LED_PARTIAL,
	LED_APPLIED_NOT_SAVED,
	/* states held until released (led_state) */
	LED_WAIT_STILL,
	LED_COLLECT_STILL,
	LED_WAIT_MOVE,
	LED_COLLECT_MOVE,
	LED_PROCESSING,
	LED_HEATED_ACTIVE,
	LED_MAINTENANCE,
	LED_INITIALIZING,
	LED_EXIT_PENDING,
	LED_MANUAL_EXIT,
};

enum led_admission { LED_ADMITTED, LED_DUPLICATE, LED_STALE, LED_INVALID, LED_SHUTDOWN, LED_CONFLICT };
struct led_token {
	enum led_owner owner;
	uint32_t session;
	uint32_t request_id;
};

/* Nonzero identities for requests and events; keep them across retries (a repeated event id is not shown again). */
uint32_t led_request_id(void);
uint32_t led_event_id(void);
/* A new session for this owner; its previous state and any older token are dropped. */
struct led_token led_begin(enum led_owner owner, uint32_t request_id);
/* Hold a state for this owner until LED_NONE or a terminal result; revision must increase within a session. */
enum led_admission led_state(struct led_token token, uint32_t revision, enum led_semantic semantic);
/* A one-shot result; a terminal one (anything but the acks) also releases the owner's state. */
enum led_admission led_result(struct led_token token, uint32_t event_id, enum led_semantic semantic);
enum led_admission
led_request_event(enum led_owner owner, uint32_t request_id, uint32_t event_id, enum led_semantic semantic);

/* SW0. A press gets a generation from led_button_input (which cancels any count still showing).
 * On BL702S blue means keep holding and green means release. A finished group of clicks shows that many
 * short flashes, LED_BUTTON_CYCLE_MS each. led_button_exit hands a held press over to the exit fade. */
#define LED_BUTTON_CYCLE_MS 500U
#define LED_BUTTON_GROUP_MAX 20U
#ifdef ZC_BOARD_BL702S
#define LED_BUTTON_HOLD_MS ZC_BUTTON_HOLD_MS
#else
#define LED_BUTTON_HOLD_MS 1000U
#endif
uint32_t led_button_input(void);
enum led_admission led_button_group(uint32_t generation, uint32_t count);
enum led_admission led_button_hold(uint32_t generation, bool active, uint32_t started_ms);
enum led_admission led_button_exit(struct led_token token, uint32_t revision, uint32_t generation);
/* The board has a usable LED. */
bool led_output_enabled(void);
/* How long a manual exit stays reversible (the caller's wait); the fade itself is shorter. */
#define LED_MANUAL_EXIT_MS 1800U
/* Six seconds of fast green blinks; a repeat inside the window does not extend it. */
void led_identify(void);

struct led_connection_facts {
	bool healthy;
	bool output_ready;
	bool radio_required;
	bool paired;
	bool pairing;
};
void led_connection_publish(const struct led_connection_facts *facts);
enum led_power_state { LED_POWER_BATTERY, LED_POWER_CHARGING, LED_POWER_CHARGED, LED_POWER_EXTERNAL_UNKNOWN };
void led_power_publish(enum led_power_state state, bool low);
enum led_fault_kind {
	LED_FAULT_NONE,
	LED_FAULT_SENSOR_MISSING,
	LED_FAULT_SENSOR,
	LED_FAULT_SYSTEM,
	LED_FAULT_SAFETY
};
/* A fault shows while set. A new nonzero protection_id also shows it for six seconds after it is cleared. */
void led_status_changed(void);
void led_fault_publish(enum led_owner owner, enum led_fault_kind fault, uint32_t protection_id);
void led_maintenance_publish(enum led_owner owner, bool active);
void led_test_mode_publish(bool active);
void led_operation_publish(enum led_owner owner, bool ota_active, bool heated_active);
/* Dark for good: nothing is shown after this. led_shutdown also waits (at most 50 ms) until the LED is off. */
void led_quiesce(void);
void led_shutdown(void);

#endif
