/*
 * Fan Activator — bsment_fan_01
 *
 * Main loop: init relay/BME280/Thread/FSM, then once per FAN_TICK_INTERVAL_SEC
 * read the sensor, advance the FSM, drive the relay, and report over CoAP.
 *
 * No event queue (unlike the sibling vibration-monitor project's main.c) —
 * this node is a fixed-rate control loop over one actuator, not an
 * async multi-stage collection pipeline, so a plain k_sleep loop is the
 * simplest thing that's still correct. See fsm.c's header comment.
 */

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "fsm.h"
#include "relay.h"
#include "sensor_bme280.h"
#include "thread.h"

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

int main(void)
{
	LOG_INF("=== Fan Activator (%s) ===", CONFIG_FAN_NODE_NAME);

	int err = relay_init();
	if (err) {
		/* Fail-safe requirement is "relay OFF on boot" — if we can't
		 * even configure the GPIO, there is nothing further this
		 * firmware can safely do to actuate the fan, but Thread/CoAP
		 * reporting can still run so the fault is visible on the Pi
		 * dashboard rather than silently going dark. */
		LOG_ERR("Relay init failed (%d) — continuing without actuation", err);
	}

	err = bme280_init();
	if (err) {
		LOG_ERR("BME280 init failed (%d) — FSM will see stale/zero readings", err);
	}

	err = thread_init();
	if (err) {
		LOG_ERR("Thread init failed (%d)", err);
	}

	fan_fsm_init();

	while (1) {
		bme280_reading_t reading = { 0 };
		int rerr = bme280_read(&reading);
		if (rerr) {
			/* Sensor read failed this tick — hold the FSM at its
			 * last known temp/humidity rather than feeding it a
			 * zeroed reading, which would look like a huge
			 * negative delta and could spuriously affect
			 * hysteresis. fan_fsm_tick() is still called so
			 * schedule/cooldown timers keep advancing. */
			fan_status_t last;
			fan_fsm_get_status(&last);
			reading.temp_x100     = last.temp_x100;
			reading.humidity_x100 = last.humidity_x100;
		}

		fan_fsm_tick(reading.temp_x100, reading.humidity_x100);

		fan_status_t status;
		fan_fsm_get_status(&status);

		if (thread_is_connected()) {
			int terr = thread_report_status(&status);
			if (terr) {
				LOG_WRN("CoAP report failed (%d)", terr);
			}
		} else {
			LOG_DBG("Thread not connected — skipping this tick's report");
		}

		k_sleep(K_SECONDS(FAN_TICK_INTERVAL_SEC));
	}

	return 0;
}
