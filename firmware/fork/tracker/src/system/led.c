/* BL702-PORT: the status LED, replacing the fork's display engine (see led.h for what it shows).
 *
 * Callers record facts under one lock and wake the LED thread; only that thread touches the hardware. Each pass it
 * picks the most urgent display, works out where in that display's pattern it is, writes one frame and sleeps
 * until the next edge (or the next 20 ms frame of a fade). */
#include "globals.h"
#include <zephyr/kernel.h>
#include "led_internal.h"
#include "led_sync.h"
#include "status.h"
#if CONFIG_LED_NETWORK_SYNC
#include "connection/esb.h"
#endif

enum color { DARK = LED_HW_DARK, GREEN = LED_HW_GREEN, BLUE = LED_HW_BLUE, ALERT = LED_HW_RED, CYAN = LED_HW_CYAN };
enum shape { SOLID, RISE, FALL };
struct step {
	uint16_t ms;
	uint8_t color;
	uint8_t shape;
};
struct pattern {
	const char *name;
	const struct step *steps;
	uint8_t count;
	bool loop;
};
#define PATTERN(name, loop, ...)                                                                                     \
	{name, (const struct step[]){__VA_ARGS__}, sizeof((struct step[]){__VA_ARGS__}) / sizeof(struct step), loop}

/* Steady signals, then cues by rank: the first one that applies is shown. */
enum display {
	SHOW_NORMAL,
	SHOW_LOW,
	SHOW_TEST,
	SHOW_TEST_LOW,
	SHOW_NC,
	SHOW_BUSY,
	SHOW_MOVE,
	SHOW_STILL,
	SHOW_IDENTIFY,
	SHOW_FAULT,
	SHOW_EXIT,
	SHOW_ACK,
	SHOW_OK,
	SHOW_FAIL,
	SHOW_COUNT,
	SHOW_HOLD,
	SHOW_OFF,
};
#define SYNC_PULSE(color, interval) {LED_SYNC_ON_MS, color, SOLID}, {interval - LED_SYNC_ON_MS, DARK, SOLID}
static const struct pattern patterns[] = {
	[SHOW_NORMAL] = PATTERN("normal", true, SYNC_PULSE(GREEN, LED_SYNC_PERIOD_MS)),
	[SHOW_LOW] = PATTERN("low", true, SYNC_PULSE(GREEN, LED_SYNC_PERIOD_MS / 2),
			     SYNC_PULSE(BLUE, LED_SYNC_PERIOD_MS / 2)),
	[SHOW_TEST] = PATTERN("test", true, SYNC_PULSE(CYAN, LED_SYNC_PERIOD_MS)),
	[SHOW_TEST_LOW] = PATTERN("test_low", true, SYNC_PULSE(CYAN, LED_SYNC_PERIOD_MS / 2),
				  SYNC_PULSE(BLUE, LED_SYNC_PERIOD_MS / 2)),
#undef SYNC_PULSE
	[SHOW_NC] = PATTERN("nc", true, {120, CYAN, SOLID}, {1880, DARK, SOLID}),
	[SHOW_BUSY] = PATTERN("busy", true, {1500, GREEN, RISE}, {1500, GREEN, FALL}, {1000, DARK, SOLID}),
	[SHOW_MOVE] = PATTERN("move", true, {200, GREEN, SOLID}, {200, DARK, SOLID}, {200, GREEN, SOLID}, {1400, DARK, SOLID}),
	[SHOW_STILL] = PATTERN("still", true, {1000, GREEN, SOLID}),
	[SHOW_IDENTIFY] = PATTERN("identify", true, {200, GREEN, SOLID}, {200, DARK, SOLID}),
	[SHOW_FAULT] = PATTERN("fault", true, {800, ALERT, SOLID}, {200, DARK, SOLID}, {800, ALERT, SOLID}, {3200, DARK, SOLID}),
	[SHOW_EXIT] = PATTERN("exit", false, {250, DARK, SOLID}, {1000, GREEN, FALL}, {250, DARK, SOLID}),
	[SHOW_ACK] = PATTERN("ack", false, {200, GREEN, SOLID}, {600, DARK, SOLID}),
	[SHOW_OK] = PATTERN("ok", false, {200, GREEN, SOLID}, {200, DARK, SOLID}, {200, GREEN, SOLID}, {200, DARK, SOLID},
			    {200, GREEN, SOLID}, {600, DARK, SOLID}),
	[SHOW_FAIL] = PATTERN("fail", false, {800, ALERT, SOLID}, {600, DARK, SOLID}),
	[SHOW_COUNT] = PATTERN("count", true, {80, GREEN, SOLID}, {LED_BUTTON_CYCLE_MS - 80, DARK, SOLID}),
#ifdef ZC_BOARD_BL702S
	[SHOW_HOLD] = PATTERN("hold", false, {LED_BUTTON_HOLD_MS, BLUE, SOLID},
			      {ZC_BUTTON_CANCEL_MS - LED_BUTTON_HOLD_MS, GREEN, SOLID}),
#else
	[SHOW_HOLD] = PATTERN("hold", true, {500, GREEN, SOLID}, {500, DARK, SOLID}),
#endif
	[SHOW_OFF] = PATTERN("off", true, {1000, DARK, SOLID}),
};
#define FRAME_MS 20U	      /* fade frame */
#define IDENTIFY_MS 6000U
#define PROTECTION_MS 6000U

/* Facts, under `lock`. */
static struct k_spinlock lock;
static struct {
	uint32_t session, revision, since_ms, last_event;
	enum led_semantic state;
	enum led_fault_kind fault;
	uint32_t protection_id, protection_until;
	bool maintenance, heated;
} owners[LED_OWNER_COUNT];
static struct {
	enum display show; /* SHOW_OFF when nothing is playing */
	uint32_t start_ms, length_ms;
} cue = {.show = SHOW_OFF};
static struct {
	uint32_t generation, held_since;
	bool held;
} button;
static struct led_connection_facts link;
static enum led_power_state power;
static bool low, test_mode, identify, quiesced, dark;
static uint32_t identify_until, counter;

static K_SEM_DEFINE(changed, 0, 1);
static K_SEM_DEFINE(off_done, 0, 1);
static void led_thread(void);
K_THREAD_DEFINE(led_thread_id, CONFIG_LED_THREAD_STACK_SIZE, led_thread, NULL, NULL, NULL, LED_THREAD_PRIORITY, 0, 0);

static uint32_t now_ms(void)
{
	return k_uptime_get_32();
}
static bool reached(uint32_t now, uint32_t deadline)
{
	return (int32_t)(now - deadline) >= 0;
}
static uint32_t pattern_ms(enum display show)
{
	uint32_t total = 0;
	for (unsigned i = 0; i < patterns[show].count; i++) {
		total += patterns[show].steps[i].ms;
	}
	return total;
}
static uint32_t next_id(void)
{
	k_spinlock_key_t key = k_spin_lock(&lock);
	if (++counter == 0) {
		++counter;
	}
	uint32_t id = counter;
	k_spin_unlock(&lock, key);
	return id;
}
uint32_t led_request_id(void)
{
	return next_id();
}
uint32_t led_event_id(void)
{
	return next_id();
}

/* Callers hold `lock`. */
static void play(enum display show, uint32_t length_ms)
{
	cue.show = show;
	cue.start_ms = now_ms();
	cue.length_ms = length_ms;
}
static bool owner_ok(enum led_owner owner)
{
	return (unsigned)owner < LED_OWNER_COUNT;
}
static bool terminal(enum led_semantic semantic)
{
	return semantic >= LED_CANCELLED && semantic <= LED_APPLIED_NOT_SAVED;
}
static enum led_admission show_result(enum led_owner owner, uint32_t event_id, enum led_semantic semantic)
{
	enum display show = semantic == LED_SUCCESS			  ? SHOW_OK
			    : semantic >= LED_REJECTED && semantic <= LED_APPLIED_NOT_SAVED ? SHOW_FAIL
			    : semantic >= LED_INPUT_ACK && semantic <= LED_CANCELLED ? SHOW_ACK
										      : SHOW_OFF;
	if (show == SHOW_OFF) {
		return LED_INVALID;
	}
	if (event_id && event_id == owners[owner].last_event) {
		return LED_DUPLICATE;
	}
	owners[owner].last_event = event_id;
	play(show, pattern_ms(show));
	return LED_ADMITTED;
}
static void wake(enum led_admission result)
{
	if (result == LED_ADMITTED) {
		k_sem_give(&changed);
	}
}

struct led_token led_begin(enum led_owner owner, uint32_t request_id)
{
	struct led_token token = {.owner = owner, .request_id = request_id};
	if (!owner_ok(owner)) {
		return token;
	}
	k_spinlock_key_t key = k_spin_lock(&lock);
	if (!quiesced) {
		if (++counter == 0) {
			++counter;
		}
		token.session = counter;
		owners[owner].session = counter;
		owners[owner].revision = 0;
		owners[owner].state = LED_NONE;
	}
	k_spin_unlock(&lock, key);
	k_sem_give(&changed);
	return token;
}
static enum led_admission set_state(struct led_token token, uint32_t revision, enum led_semantic semantic)
{
	if (!owner_ok(token.owner) || (semantic != LED_NONE && semantic < LED_WAIT_STILL) || semantic > LED_MANUAL_EXIT) {
		return LED_INVALID;
	}
	if (quiesced) {
		return LED_SHUTDOWN;
	}
	if (!token.session || token.session != owners[token.owner].session) {
		return LED_STALE;
	}
	if ((int32_t)(revision - owners[token.owner].revision) <= 0) {
		return LED_DUPLICATE;
	}
	owners[token.owner].revision = revision;
	if (owners[token.owner].state != semantic) {
		owners[token.owner].state = semantic;
		owners[token.owner].since_ms = now_ms();
	}
	return LED_ADMITTED;
}
enum led_admission led_state(struct led_token token, uint32_t revision, enum led_semantic semantic)
{
	k_spinlock_key_t key = k_spin_lock(&lock);
	enum led_admission result = set_state(token, revision, semantic);
	k_spin_unlock(&lock, key);
	wake(result);
	return result;
}
enum led_admission led_result(struct led_token token, uint32_t event_id, enum led_semantic semantic)
{
	if (!owner_ok(token.owner)) {
		return LED_INVALID;
	}
	k_spinlock_key_t key = k_spin_lock(&lock);
	enum led_admission result = quiesced ? LED_SHUTDOWN
				    : !token.session || token.session != owners[token.owner].session
					    ? LED_STALE
					    : show_result(token.owner, event_id, semantic);
	if (result == LED_ADMITTED && terminal(semantic)) {
		owners[token.owner].state = LED_NONE;
	}
	k_spin_unlock(&lock, key);
	wake(result);
	return result;
}
enum led_admission
led_request_event(enum led_owner owner, uint32_t request_id, uint32_t event_id, enum led_semantic semantic)
{
	(void)request_id;
	if (!owner_ok(owner)) {
		return LED_INVALID;
	}
	k_spinlock_key_t key = k_spin_lock(&lock);
	enum led_admission result = quiesced ? LED_SHUTDOWN : show_result(owner, event_id, semantic);
	k_spin_unlock(&lock, key);
	wake(result);
	return result;
}

uint32_t led_button_input(void)
{
	k_spinlock_key_t key = k_spin_lock(&lock);
	if (++button.generation == 0) {
		++button.generation;
	}
	uint32_t generation = button.generation;
	button.held = false;
	if (cue.show == SHOW_COUNT) {
		cue.show = SHOW_OFF;
	}
	k_spin_unlock(&lock, key);
	k_sem_give(&changed);
	return generation;
}
enum led_admission led_button_group(uint32_t generation, uint32_t count)
{
	k_spinlock_key_t key = k_spin_lock(&lock);
	enum led_admission result = quiesced			   ? LED_SHUTDOWN
				    : !count || count > LED_BUTTON_GROUP_MAX ? LED_INVALID
				    : generation != button.generation	   ? LED_STALE
									   : LED_ADMITTED;
	if (result == LED_ADMITTED) {
		play(SHOW_COUNT, count * LED_BUTTON_CYCLE_MS);
	}
	k_spin_unlock(&lock, key);
	wake(result);
	return result;
}
enum led_admission led_button_hold(uint32_t generation, bool active, uint32_t started_ms)
{
	k_spinlock_key_t key = k_spin_lock(&lock);
	enum led_admission result = quiesced ? LED_SHUTDOWN : generation != button.generation ? LED_STALE : LED_ADMITTED;
	if (result == LED_ADMITTED) {
		result = button.held == active ? LED_DUPLICATE : LED_ADMITTED;
		if (active && !button.held) {
			button.held_since = started_ms;
		}
		button.held = active;
	}
	k_spin_unlock(&lock, key);
	wake(result);
	return result;
}
enum led_admission led_button_exit(struct led_token token, uint32_t revision, uint32_t generation)
{
	k_spinlock_key_t key = k_spin_lock(&lock);
	enum led_admission result = generation != button.generation || !button.held
		? LED_STALE : set_state(token, revision, LED_MANUAL_EXIT);
	if (result == LED_ADMITTED) {
		button.held = false;
	}
	k_spin_unlock(&lock, key);
	wake(result);
	return result;
}
bool led_output_enabled(void)
{
	return led_hw_present();
}
void led_identify(void)
{
	uint32_t now = now_ms();
	k_spinlock_key_t key = k_spin_lock(&lock);
	bool start = !quiesced && (!identify || reached(now, identify_until));
	if (start) {
		identify = true;
		identify_until = now + IDENTIFY_MS;
	}
	k_spin_unlock(&lock, key);
	if (start) {
		k_sem_give(&changed);
	}
}

void led_connection_publish(const struct led_connection_facts *facts)
{
	if (!facts) {
		return;
	}
	k_spinlock_key_t key = k_spin_lock(&lock);
	bool change = link.healthy != facts->healthy || link.radio_required != facts->radio_required;
	link = *facts;
	k_spin_unlock(&lock, key);
	if (change) {
		k_sem_give(&changed);
	}
}
void led_power_publish(enum led_power_state state, bool is_low)
{
	k_spinlock_key_t key = k_spin_lock(&lock);
	bool change = power != state || low != is_low;
	power = state;
	low = is_low;
	k_spin_unlock(&lock, key);
	if (change) {
		k_sem_give(&changed);
	}
}
void led_status_changed(void)
{
	k_sem_give(&changed);
}

void led_fault_publish(enum led_owner owner, enum led_fault_kind fault, uint32_t protection_id)
{
	if (!owner_ok(owner) || (unsigned)fault > LED_FAULT_SAFETY) {
		return;
	}
	k_spinlock_key_t key = k_spin_lock(&lock);
	bool change = owners[owner].fault != fault;
	owners[owner].fault = fault;
	if (protection_id && protection_id != owners[owner].protection_id) {
		owners[owner].protection_id = protection_id;
		owners[owner].protection_until = now_ms() + PROTECTION_MS;
		change = true;
	}
	k_spin_unlock(&lock, key);
	if (change) {
		k_sem_give(&changed);
	}
}
void led_maintenance_publish(enum led_owner owner, bool active)
{
	if (!owner_ok(owner)) {
		return;
	}
	k_spinlock_key_t key = k_spin_lock(&lock);
	bool change = owners[owner].maintenance != active;
	owners[owner].maintenance = active;
	k_spin_unlock(&lock, key);
	if (change) {
		k_sem_give(&changed);
	}
}
void led_test_mode_publish(bool active)
{
	k_spinlock_key_t key = k_spin_lock(&lock);
	bool change = test_mode != active;
	test_mode = active;
	k_spin_unlock(&lock, key);
	if (change) {
		k_sem_give(&changed);
	}
}
void led_operation_publish(enum led_owner owner, bool ota_active, bool heated_active)
{
	if (!owner_ok(owner)) {
		return;
	}
	k_spinlock_key_t key = k_spin_lock(&lock);
	bool active = ota_active || heated_active;
	bool change = owners[owner].heated != active;
	owners[owner].heated = active;
	k_spin_unlock(&lock, key);
	if (change) {
		k_sem_give(&changed);
	}
}
void led_quiesce(void)
{
	k_spinlock_key_t key = k_spin_lock(&lock);
	quiesced = true;
	button.held = false;
	k_spin_unlock(&lock, key);
	k_sem_give(&changed);
}
void led_shutdown(void)
{
	led_quiesce();
	if (!led_output_enabled()) {
		return;
	}
	k_spinlock_key_t key = k_spin_lock(&lock);
	bool done = dark;
	k_spin_unlock(&lock, key);
	if (!done) {
		(void)k_sem_take(&off_done, K_MSEC(50));
	}
}

/* What to show now, and from when its pattern runs (local ms; unused for the synced signals). Holds `lock`. */
static enum display choose(uint32_t now, uint32_t *origin)
{
	*origin = 0;
	if (quiesced) {
		return SHOW_OFF;
	}
	if (button.held) {
		*origin = button.held_since;
		return SHOW_HOLD;
	}
	if (cue.show != SHOW_OFF) {
		if (!reached(now, cue.start_ms + cue.length_ms)) {
			*origin = cue.start_ms;
			return cue.show;
		}
		cue.show = SHOW_OFF;
	}
	enum display task = SHOW_OFF;
	uint32_t task_origin = 0;
	/* The status word is atomic. Read its latest value here so that an
	 * older notification can never overwrite a more recent fault clear. */
	bool fault = get_status(SYS_STATUS_ERROR) != 0;
	for (unsigned i = 0; i < LED_OWNER_COUNT; i++) {
		enum led_semantic state = owners[i].state;
		if ((state == LED_MANUAL_EXIT || state == LED_EXIT_PENDING)
		    && !reached(now, owners[i].since_ms + pattern_ms(SHOW_EXIT))) {
			*origin = owners[i].since_ms;
			return SHOW_EXIT;
		}
		fault |= owners[i].fault != LED_FAULT_NONE
			 || (owners[i].protection_id && !reached(now, owners[i].protection_until));
		enum display want = state == LED_WAIT_STILL || state == LED_COLLECT_STILL ? SHOW_STILL
				    : state == LED_WAIT_MOVE || state == LED_COLLECT_MOVE   ? SHOW_MOVE
				    : state == LED_PROCESSING || state == LED_HEATED_ACTIVE || state == LED_MAINTENANCE
						    || owners[i].heated || owners[i].maintenance
					    ? SHOW_BUSY
					    : SHOW_OFF;
		/* a prompt that needs the user (still, move) wins over work in progress */
		if (want != SHOW_OFF && (task == SHOW_OFF || want > task)) {
			task = want;
			task_origin = owners[i].since_ms;
		}
	}
	if (fault) {
		return SHOW_FAULT;
	}
	if (identify) {
		if (!reached(now, identify_until)) {
			*origin = identify_until - IDENTIFY_MS;
			return SHOW_IDENTIFY;
		}
		identify = false;
	}
	if (task != SHOW_OFF) {
		*origin = task_origin;
		return task;
	}
	if (link.radio_required && !link.healthy) {
		return SHOW_NC;
	}
	bool batt_low = power == LED_POWER_BATTERY && low;
	return test_mode ? (batt_low ? SHOW_TEST_LOW : SHOW_TEST)
			 : (batt_low ? SHOW_LOW : SHOW_NORMAL);
}

#if CONFIG_LED_NETWORK_SYNC
static bool have_offset;
static uint32_t held_offset;
#endif
/* The receiver's clock as this tracker projects it (32768 Hz), or the local clock before the first link. */
static uint32_t sync_clock(const char **source)
{
	uint32_t local = led_sync_kernel_ticks(k_uptime_ticks(), CONFIG_SYS_CLOCK_TICKS_PER_SEC);
	*source = "local";
#if CONFIG_LED_NETWORK_SYNC
	uint32_t network;
	if (esb_get_status_clock(&local, &network)) {
		held_offset = network - local;
		have_offset = true;
		*source = "fresh";
	} else if (have_offset) {
		*source = "held";
	}
	return have_offset ? local + held_offset : local;
#else
	return local;
#endif
}

#if ZC_DIAGNOSTICS
/* Port diagnostics (CDC "ZCSTACKS"): the display now and the last changes, which tell what a tracker on battery
 * (no console) showed meanwhile. Thread-only writes; a torn read costs one dump line. */
static struct {
	uint8_t show;
	uint16_t value;
} shown = {.show = SHOW_OFF};
static struct {
	uint8_t show;
	uint32_t at_s;
} shown_log[8];
static uint8_t shown_log_n;
void zc_led_dump(void)
{
	const char *source;
	uint32_t clock = sync_clock(&source);
	printk("  led %s value %u | clock %s net %u\n", patterns[shown.show].name, shown.value, source, (unsigned)clock);
	printk("  led log:");
	for (unsigned i = 0; i < shown_log_n; i++) {
		printk(" %s@%u", patterns[shown_log[i].show].name, (unsigned)shown_log[i].at_s);
	}
	printk(" now %u\n", (unsigned)(k_uptime_get() / 1000));
}
static void remember(enum display show, uint16_t value)
{
	if (shown.show != show) {
		if (shown_log_n == ARRAY_SIZE(shown_log)) {
			memmove(shown_log, shown_log + 1, sizeof(shown_log) - sizeof(shown_log[0]));
			shown_log_n--;
		}
		shown_log[shown_log_n].show = show;
		shown_log[shown_log_n++].at_s = k_uptime_get_32() / 1000;
	}
	shown.show = show;
	shown.value = value;
}

#else
#define remember(show, value) ((void)0)
#endif

/* One pass: write the current frame, return how long until the next change. */
static uint32_t led_step(void)
{
	k_spinlock_key_t key = k_spin_lock(&lock);
	uint32_t now = now_ms(), origin;
	enum display show = choose(now, &origin);
	bool stop = quiesced;
	k_spin_unlock(&lock, key);
	if (stop || !led_output_enabled()) {
		led_hw_show(LED_HW_DARK, 0);
		key = k_spin_lock(&lock);
		dark = stop;
		k_spin_unlock(&lock, key);
		if (stop) {
			k_sem_give(&off_done);
		}
		remember(SHOW_OFF, 0);
		return UINT32_MAX;
	}
	const struct pattern *p = &patterns[show];
	uint32_t elapsed = now - origin, wait = UINT32_MAX;
	if (show == SHOW_NORMAL || show == SHOW_LOW || show == SHOW_TEST || show == SHOW_TEST_LOW) {
		const char *source;
		uint32_t clock = sync_clock(&source);
		elapsed = led_sync_phase_ms(clock, LED_SYNC_PERIOD_MS);
		wait = led_sync_wrap_ms(clock);
	} else if (show == SHOW_NC) {
		elapsed = now; /* free-running on the local clock */
#ifndef ZC_BOARD_BL702S
	} else if (show == SHOW_HOLD) {
		if (elapsed < LED_BUTTON_HOLD_MS) {
			wait = LED_BUTTON_HOLD_MS - elapsed;
			elapsed = UINT32_MAX; /* full on until the marker */
		} else {
			elapsed -= LED_BUTTON_HOLD_MS;
		}
#endif
	}
	uint8_t color = GREEN;
	uint16_t value = 10000;
	if (elapsed != UINT32_MAX) {
		uint32_t total = pattern_ms(show), phase = p->loop ? elapsed % total : elapsed;
		color = DARK;
		value = 0;
		if (phase >= total) {
			wait = FRAME_MS; /* a cue that just ended: dark until the next pass picks another display */
		}
		for (unsigned i = 0; i < p->count && phase < total; i++) {
			const struct step *s = &p->steps[i];
			if (phase >= s->ms) {
				phase -= s->ms;
				continue;
			}
			uint32_t left = s->ms - phase;
			color = s->color;
			/* fades are squared: a linear duty ramp looks like it jumps at the dark end */
			uint32_t x = s->shape == RISE ? phase * 100U / s->ms : s->shape == FALL ? left * 100U / s->ms : 100U;
			value = color == DARK ? 0 : x * x;
			if (s->shape != SOLID && left > FRAME_MS) {
				left = FRAME_MS;
			}
			if (left < wait) {
				wait = left;
			}
			break;
		}
	}
	led_hw_show(color, value);
	remember(show, value);
	/* wake when a timed state ends even if nothing calls in */
	return wait > 1000 ? 1000 : wait;
}
static void led_thread(void)
{
	led_hw_init();
	for (;;) {
		uint32_t wait = led_step();
		(void)k_sem_take(&changed, wait == UINT32_MAX ? K_FOREVER : K_MSEC(wait));
	}
}
