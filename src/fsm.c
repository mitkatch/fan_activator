/*
 * fsm.c — Relay activation state machine (bsment_fan_01)
 *
 * See fsm.h for the state/trigger-reason documentation. This file is the
 * synchronous tick evaluator: fan_fsm_tick() is called once per
 * FAN_TICK_INTERVAL_SEC from main.c's loop (after a fresh BME280 read),
 * and does everything for that tick — manual-override check, top-of-hour
 * housekeeping, state evaluation, relay drive — before returning. There's
 * no event queue here (unlike the sibling vibration-monitor project's
 * fsm.c): a fixed-rate control loop over a single physical actuator has no
 * async collection pipeline to decouple, so a plain function called from a
 * k_sleep loop is the simplest thing that's still correct, and matches how
 * main.c and this fsm.c stay small.
 *
 * NO REAL-TIME CLOCK: "top of hour" is implemented relative to boot
 * uptime — the first boundary fires at +1h of uptime, not the next
 * wall-clock hour. Flagged in fsm.h and in the delivery notes; there is no
 * time-sync mechanism on this mesh today to do otherwise.
 */

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <stdlib.h>
#include <string.h>

#include "fsm.h"
#include "relay.h"

LOG_MODULE_REGISTER(fan_fsm, LOG_LEVEL_INF);

#define SECONDS_PER_HOUR        3600U

BUILD_ASSERT(SECONDS_PER_HOUR % FAN_TICK_INTERVAL_SEC == 0,
	     "tick interval must divide evenly into an hour");

/* ──────────────────────────────────────────────
 * Module state
 * ────────────────────────────────────────────── */
static fan_state_t  state = FAN_STATE_SCHEDULED_IDLE;
static fan_override_t override_value = FAN_OVERRIDE_AUTO;

static int16_t  baseline_temp_x100;
static uint16_t baseline_humidity_x100;

static uint32_t seconds_into_hour;      /* 0 .. SECONDS_PER_HOUR, wraps    */
static uint32_t scheduled_run_remaining_sec;
static uint32_t cooldown_remaining_sec;
static uint32_t fan_on_seconds_this_hour;

/* Latched per-cause flags while in OVERRIDE_ACTIVE — override clears only
 * once BOTH have dropped below their release margins (each is latched
 * independently since either can trigger/release on its own). */
static bool temp_override_latched;
static bool humidity_override_latched;

static fan_status_t last_status;

/* A lock is enough here: fan_fsm_tick() runs from the main thread, while
 * fan_fsm_set_override()/fan_fsm_get_override() are called from the
 * OpenThread thread (CoAP "override" resource handler in thread.c). */
K_MUTEX_DEFINE(override_lock);

/* ──────────────────────────────────────────────
 * Helpers
 * ────────────────────────────────────────────── */
static void reset_baseline(int16_t temp_x100, uint16_t humidity_x100)
{
	baseline_temp_x100     = temp_x100;
	baseline_humidity_x100 = humidity_x100;
	LOG_INF("Baseline reset: temp=%d.%02d humidity=%d.%02d",
		baseline_temp_x100 / 100, abs(baseline_temp_x100 % 100),
		baseline_humidity_x100 / 100, baseline_humidity_x100 % 100);
}

static void enter_state(fan_state_t s)
{
	if (s == state) {
		return;
	}
	state = s;
	switch (s) {
	case FAN_STATE_SCHEDULED_IDLE:
		LOG_INF("-> SCHEDULED_IDLE");
		break;
	case FAN_STATE_SCHEDULED_RUN:
		LOG_INF("-> SCHEDULED_RUN (%u s)", scheduled_run_remaining_sec);
		break;
	case FAN_STATE_OVERRIDE_ACTIVE:
		LOG_INF("-> OVERRIDE_ACTIVE");
		break;
	case FAN_STATE_OVERRIDE_COOLDOWN:
		LOG_INF("-> OVERRIDE_COOLDOWN (%u s)", cooldown_remaining_sec);
		break;
	}
}

/* Returns true if either environmental trigger condition is currently met. */
static bool check_env_triggers(int32_t temp_delta, int32_t humidity_delta,
				fan_trigger_reason_t *reason_out)
{
	bool temp_trip = temp_delta >= CONFIG_FAN_TEMP_TRIGGER_DELTA_X100;
	bool hum_trip  = humidity_delta >= CONFIG_FAN_HUMIDITY_TRIGGER_DELTA_X100;

	if (!temp_trip && !hum_trip) {
		return false;
	}
	/* Temperature takes reporting priority when both trip simultaneously —
	 * arbitrary but deterministic; both latches are still tracked
	 * independently for hysteresis regardless of which one is reported. */
	*reason_out = temp_trip ? FAN_TRIGGER_TEMP_OVERRIDE : FAN_TRIGGER_HUMIDITY_OVERRIDE;
	return true;
}

/* ──────────────────────────────────────────────
 * Public API
 * ────────────────────────────────────────────── */
void fan_fsm_init(void)
{
	baseline_temp_x100     = CONFIG_FAN_INITIAL_BASELINE_TEMP_X100;
	baseline_humidity_x100 = CONFIG_FAN_INITIAL_BASELINE_HUMIDITY_X100;
	seconds_into_hour       = 0;
	state                   = FAN_STATE_SCHEDULED_IDLE;
	override_value          = FAN_OVERRIDE_AUTO;

	memset(&last_status, 0, sizeof(last_status));
	last_status.baseline_temp_x100     = baseline_temp_x100;
	last_status.baseline_humidity_x100 = baseline_humidity_x100;
	last_status.state                  = state;

	LOG_INF("FSM initialized — initial baseline temp=%d.%02d humidity=%d.%02d "
		"(tick=%ds, held until first natural top-of-hour reset)",
		baseline_temp_x100 / 100, abs(baseline_temp_x100 % 100),
		baseline_humidity_x100 / 100, baseline_humidity_x100 % 100,
		FAN_TICK_INTERVAL_SEC);
}

void fan_fsm_set_override(fan_override_t override)
{
	k_mutex_lock(&override_lock, K_FOREVER);
	override_value = override;
	k_mutex_unlock(&override_lock);
	LOG_INF("Manual override -> %d", override);
}

fan_override_t fan_fsm_get_override(void)
{
	k_mutex_lock(&override_lock, K_FOREVER);
	fan_override_t v = override_value;
	k_mutex_unlock(&override_lock);
	return v;
}

void fan_fsm_tick(int16_t temp_x100, uint16_t humidity_x100)
{
	/* ── Top-of-hour housekeeping — runs every tick regardless of manual
	 * override, so schedule/baseline bookkeeping stays correct for when
	 * AUTO mode resumes. Only the relay's physical drive is gated by the
	 * override check below. ────────────────────────────────────────── */
	bool top_of_hour = false;

	seconds_into_hour += FAN_TICK_INTERVAL_SEC;
	if (seconds_into_hour >= SECONDS_PER_HOUR) {
		seconds_into_hour -= SECONDS_PER_HOUR;
		top_of_hour = true;
	}

	if (top_of_hour) {
		/* Rule 5: baseline reset uses the CURRENT reading, not the
		 * previous baseline. */
		reset_baseline(temp_x100, humidity_x100);
		fan_on_seconds_this_hour = 0;
	}

	/* ── Manual override — checked first, before schedule/threshold
	 * evaluation, per PROMPT.md. Bypasses the autonomous FSM state
	 * evaluation entirely (state is frozen) but relay is driven directly. */
	fan_override_t ov = fan_fsm_get_override();
	if (ov != FAN_OVERRIDE_AUTO) {
		bool on = (ov == FAN_OVERRIDE_FORCE_ON);
		relay_set(on);
		if (on) {
			fan_on_seconds_this_hour += FAN_TICK_INTERVAL_SEC;
		}

		last_status.temp_x100                 = temp_x100;
		last_status.humidity_x100             = humidity_x100;
		last_status.baseline_temp_x100        = baseline_temp_x100;
		last_status.baseline_humidity_x100    = baseline_humidity_x100;
		last_status.relay_on                  = on;
		last_status.trigger_reason            = FAN_TRIGGER_MANUAL;
		last_status.fan_on_seconds_this_hour  = fan_on_seconds_this_hour;
		last_status.state                     = state;
		return;
	}

	/* ── Autonomous evaluation (AUTO mode) ───────────────────────────── */
	int32_t temp_delta     = (int32_t)temp_x100 - (int32_t)baseline_temp_x100;
	int32_t humidity_delta = (int32_t)humidity_x100 - (int32_t)baseline_humidity_x100;

	fan_trigger_reason_t reason = FAN_TRIGGER_NONE;
	bool relay_on = false;

	switch (state) {

	case FAN_STATE_SCHEDULED_IDLE: {
		fan_trigger_reason_t env_reason;
		if (top_of_hour) {
			scheduled_run_remaining_sec = (uint32_t)CONFIG_FAN_SCHEDULED_RUN_MINUTES * 60;
			enter_state(FAN_STATE_SCHEDULED_RUN);
			relay_on = true;
			reason   = FAN_TRIGGER_SCHEDULE;
		} else if (check_env_triggers(temp_delta, humidity_delta, &env_reason)) {
			temp_override_latched     = temp_delta >= CONFIG_FAN_TEMP_TRIGGER_DELTA_X100;
			humidity_override_latched = humidity_delta >= CONFIG_FAN_HUMIDITY_TRIGGER_DELTA_X100;
			enter_state(FAN_STATE_OVERRIDE_ACTIVE);
			relay_on = true;
			reason   = env_reason;
		} else {
			relay_on = false;
			reason   = FAN_TRIGGER_NONE;
		}
		break;
	}

	case FAN_STATE_SCHEDULED_RUN: {
		fan_trigger_reason_t env_reason;
		if (check_env_triggers(temp_delta, humidity_delta, &env_reason)) {
			/* Preempt/extend: transition straight through without
			 * ever setting the relay OFF — it's already ON. */
			temp_override_latched     = temp_delta >= CONFIG_FAN_TEMP_TRIGGER_DELTA_X100;
			humidity_override_latched = humidity_delta >= CONFIG_FAN_HUMIDITY_TRIGGER_DELTA_X100;
			enter_state(FAN_STATE_OVERRIDE_ACTIVE);
			relay_on = true;
			reason   = env_reason;
		} else if (scheduled_run_remaining_sec <= FAN_TICK_INTERVAL_SEC) {
			scheduled_run_remaining_sec = 0;
			enter_state(FAN_STATE_SCHEDULED_IDLE);
			relay_on = false;
			reason   = FAN_TRIGGER_NONE;
		} else {
			scheduled_run_remaining_sec -= FAN_TICK_INTERVAL_SEC;
			relay_on = true;
			reason   = FAN_TRIGGER_SCHEDULE;
		}
		break;
	}

	case FAN_STATE_OVERRIDE_ACTIVE: {
		/* Update latches independently — each releases when its own
		 * delta drops below its own release margin (hysteresis). */
		if (temp_override_latched && temp_delta < CONFIG_FAN_TEMP_RELEASE_DELTA_X100) {
			temp_override_latched = false;
		}
		if (humidity_override_latched && humidity_delta < CONFIG_FAN_HUMIDITY_RELEASE_DELTA_X100) {
			humidity_override_latched = false;
		}
		/* A fresh trip on the other axis can re-latch while active. */
		if (temp_delta >= CONFIG_FAN_TEMP_TRIGGER_DELTA_X100) {
			temp_override_latched = true;
		}
		if (humidity_delta >= CONFIG_FAN_HUMIDITY_TRIGGER_DELTA_X100) {
			humidity_override_latched = true;
		}

		if (!temp_override_latched && !humidity_override_latched) {
			cooldown_remaining_sec = CONFIG_FAN_COOLDOWN_SECONDS;
			enter_state(FAN_STATE_OVERRIDE_COOLDOWN);
			relay_on = false;
			reason   = FAN_TRIGGER_NONE;
		} else {
			relay_on = true;
			reason   = temp_override_latched ? FAN_TRIGGER_TEMP_OVERRIDE
							  : FAN_TRIGGER_HUMIDITY_OVERRIDE;
		}
		break;
	}

	case FAN_STATE_OVERRIDE_COOLDOWN: {
		relay_on = false;
		reason   = FAN_TRIGGER_NONE;
		if (cooldown_remaining_sec <= FAN_TICK_INTERVAL_SEC) {
			cooldown_remaining_sec = 0;
			enter_state(FAN_STATE_SCHEDULED_IDLE);
		} else {
			cooldown_remaining_sec -= FAN_TICK_INTERVAL_SEC;
		}
		break;
	}
	}

	relay_set(relay_on);
	if (relay_on) {
		fan_on_seconds_this_hour += FAN_TICK_INTERVAL_SEC;
	}

	last_status.temp_x100                = temp_x100;
	last_status.humidity_x100            = humidity_x100;
	last_status.baseline_temp_x100       = baseline_temp_x100;
	last_status.baseline_humidity_x100   = baseline_humidity_x100;
	last_status.relay_on                 = relay_on;
	last_status.trigger_reason           = reason;
	last_status.fan_on_seconds_this_hour = fan_on_seconds_this_hour;
	last_status.state                    = state;
}

void fan_fsm_get_status(fan_status_t *out)
{
	*out = last_status;
}
