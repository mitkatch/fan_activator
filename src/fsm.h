/*
 * fsm.h — Relay activation state machine (bsment_fan_01)
 *
 * States:
 *   FAN_STATE_SCHEDULED_IDLE    — waiting for the next top-of-hour scheduled
 *                                 run or an environmental override.
 *   FAN_STATE_SCHEDULED_RUN     — relay ON for CONFIG_FAN_SCHEDULED_RUN_MINUTES,
 *                                 started at the top of the hour.
 *   FAN_STATE_OVERRIDE_ACTIVE   — relay ON because temperature and/or humidity
 *                                 exceeded the hourly baseline by more than
 *                                 the configured trigger delta. Preempts /
 *                                 extends a scheduled run in progress — the
 *                                 relay is never cycled off-then-on when a
 *                                 scheduled run transitions straight into an
 *                                 override.
 *   FAN_STATE_OVERRIDE_COOLDOWN — relay OFF, enforcing CONFIG_FAN_COOLDOWN_SECONDS
 *                                 minimum off-time after an override release
 *                                 before anything is allowed to re-trigger it.
 *
 * Trigger sources — wire values 0/1/2 fixed by PROMPT_COMM.md / engine_thread.py
 * (Python struct format on the Pi side, not this repo):
 *   FAN_TRIGGER_SCHEDULE          = 0 — top-of-hour scheduled run.
 *   FAN_TRIGGER_TEMP_OVERRIDE     = 1 — temperature delta over baseline.
 *   FAN_TRIGGER_HUMIDITY_OVERRIDE = 2 — humidity delta over baseline.
 *   FAN_TRIGGER_NONE              = 3 — EXTENSION: relay off, nothing pending.
 *   FAN_TRIGGER_MANUAL            = 4 — EXTENSION: CoAP override forcing the
 *                                    relay, so the Pi dashboard doesn't have
 *                                    to infer "not schedule, not env" by
 *                                    elimination.
 * The two extensions are placed after the three backend-defined values
 * (0/1/2) precisely so they can't collide with them.
 *
 * Manual override (independent of the autonomous FSM logic below) is checked
 * first, every tick, before schedule/threshold evaluation — see fsm.c.
 *
 * No real-time clock: this board has no RTC and the mesh has no time-sync
 * mechanism today (hvac-vibration-monitor doesn't have one either). "Top of
 * hour" is therefore implemented relative to boot time — the first boundary
 * fires at +1h of uptime, not at the next wall-clock hour. This is a
 * deliberate, documented simplification; flagged again in fsm.c and in the
 * delivery notes.
 */

#ifndef FSM_H
#define FSM_H

#include <stdint.h>
#include <stdbool.h>

/* Tick / reporting cadence — aligned with the sibling HVAC-Vibe sensor
 * nodes' BURST_INTERVAL_SEC (hvac-vibration-monitor/src/fsm.c), since
 * PROMPT.md asks to match existing cadence absent a reason to differ.
 * Shared with main.c so the sleep loop and the FSM's internal hour/cooldown
 * countdowns can never drift apart. */
#define FAN_TICK_INTERVAL_SEC   10

/* ──────────────────────────────────────────────
 * States
 * ────────────────────────────────────────────── */
typedef enum {
	FAN_STATE_SCHEDULED_IDLE,
	FAN_STATE_SCHEDULED_RUN,
	FAN_STATE_OVERRIDE_ACTIVE,
	FAN_STATE_OVERRIDE_COOLDOWN,
} fan_state_t;

/* ──────────────────────────────────────────────
 * Trigger reason (wire value — sent in fan_report_body_t.trigger_reason, see thread.c)
 * ────────────────────────────────────────────── */
typedef enum {
	FAN_TRIGGER_SCHEDULE          = 0,
	FAN_TRIGGER_TEMP_OVERRIDE     = 1,
	FAN_TRIGGER_HUMIDITY_OVERRIDE = 2,
	FAN_TRIGGER_NONE              = 3, /* addition — relay off */
	FAN_TRIGGER_MANUAL            = 4, /* addition — CoAP override forcing relay */
} fan_trigger_reason_t;

/* ──────────────────────────────────────────────
 * Manual override value (CoAP-writable resource — see thread.c)
 * ────────────────────────────────────────────── */
typedef enum {
	FAN_OVERRIDE_AUTO      = 0, /* FSM runs normally                */
	FAN_OVERRIDE_FORCE_ON  = 1, /* relay forced ON, FSM eval skipped  */
	FAN_OVERRIDE_FORCE_OFF = 2, /* relay forced OFF, FSM eval skipped */
} fan_override_t;

/* ──────────────────────────────────────────────
 * Status snapshot — the FSM's view of the world for one tick, consumed by
 * thread.c to build the CoAP telemetry report.
 * ────────────────────────────────────────────── */
typedef struct {
	int16_t  temp_x100;             /* current BME280 temperature, degC x100 */
	uint16_t humidity_x100;         /* current BME280 humidity, %RH x100     */
	int16_t  baseline_temp_x100;    /* active hourly baseline, degC x100     */
	uint16_t baseline_humidity_x100;/* active hourly baseline, %RH x100      */
	bool     relay_on;
	fan_trigger_reason_t trigger_reason;
	uint32_t fan_on_seconds_this_hour;
	fan_state_t state;
} fan_status_t;

/* ──────────────────────────────────────────────
 * Public API
 * ────────────────────────────────────────────── */

/** Initialize the FSM. Relay starts OFF (see relay_init()). Call once at boot. */
void fan_fsm_init(void);

/**
 * Advance the FSM by one tick (FAN_TICK_INTERVAL_SEC — see fsm.c).
 *
 * Reads the current sensor values, checks the manual override first, then
 * (if AUTO) evaluates schedule / environmental thresholds / hysteresis /
 * cooldown, and finally drives the relay via relay_set().
 *
 * @param temp_x100      Current BME280 temperature reading, degC x100.
 * @param humidity_x100  Current BME280 humidity reading, %RH x100.
 */
void fan_fsm_tick(int16_t temp_x100, uint16_t humidity_x100);

/** Set the manual override value. Thread-safe — callable from the CoAP
 *  resource handler (OpenThread thread) while fan_fsm_tick() runs elsewhere. */
void fan_fsm_set_override(fan_override_t override);

/** Current manual override value (for logging/diagnostics). */
fan_override_t fan_fsm_get_override(void);

/** Copy out the most recent status snapshot (for CoAP reporting). */
void fan_fsm_get_status(fan_status_t *out);

#endif /* FSM_H */
