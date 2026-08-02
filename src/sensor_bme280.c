/*
 * sensor_bme280.c — BME280 temperature/humidity driver
 *
 * Mirrors hvac-vibration-monitor/src/sensor_bme280.c: Zephyr's built-in
 * BME280 sensor driver via the sensor API, same fixed-point conversion
 * (degC x100, %RH x100). This file only talks to the BME280 — no FSM,
 * no CoAP.
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/logging/log.h>

#include "sensor_bme280.h"

LOG_MODULE_REGISTER(bme280, LOG_LEVEL_INF);

static const struct device *bme280_dev;
static bool initialized;

int bme280_init(void)
{
	bme280_dev = DEVICE_DT_GET_OR_NULL(DT_NODELABEL(bme280));

	if (!bme280_dev) {
		LOG_ERR("BME280: Not configured in devicetree");
		return -ENODEV;
	}

	if (!device_is_ready(bme280_dev)) {
		LOG_ERR("BME280: Device exists but not ready");
		return -ENODEV;
	}

	initialized = true;
	LOG_INF("BME280: Initialized (temp/humidity)");
	return 0;
}

int bme280_read(bme280_reading_t *reading)
{
	if (!initialized || !bme280_dev) {
		reading->valid = false;
		return -ENODEV;
	}

	int err = sensor_sample_fetch(bme280_dev);
	if (err) {
		LOG_ERR("BME280: Sample fetch failed (err %d)", err);
		reading->valid = false;
		return err;
	}

	struct sensor_value temp;
	err = sensor_channel_get(bme280_dev, SENSOR_CHAN_AMBIENT_TEMP, &temp);
	if (err) {
		LOG_ERR("BME280: Temp read failed (err %d)", err);
		reading->valid = false;
		return err;
	}
	/* degC x100, e.g. 23.50 degC -> 2350 (matches HVAC-Vibe convention) */
	reading->temp_x100 = (int16_t)(temp.val1 * 100 + temp.val2 / 10000);

	struct sensor_value hum;
	err = sensor_channel_get(bme280_dev, SENSOR_CHAN_HUMIDITY, &hum);
	if (err) {
		LOG_ERR("BME280: Humidity read failed (err %d)", err);
		reading->valid = false;
		return err;
	}
	reading->humidity_x100 = (uint16_t)(hum.val1 * 100 + hum.val2 / 10000);

	reading->valid = true;

	LOG_DBG("BME280: T=%d.%02d degC H=%d.%02d %%",
		reading->temp_x100 / 100, abs(reading->temp_x100 % 100),
		reading->humidity_x100 / 100, reading->humidity_x100 % 100);

	return 0;
}
