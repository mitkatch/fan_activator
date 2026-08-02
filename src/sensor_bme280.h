/*
 * sensor_bme280.h — BME280 temperature/humidity driver (bsment_fan_01)
 *
 * Same Zephyr sensor-subsystem approach as hvac-vibration-monitor/src/
 * sensor_bme280.c: DEVICE_DT_GET_OR_NULL(DT_NODELABEL(bme280)), same I2C
 * wiring/address. Pressure is read by the sibling project but isn't part
 * of this node's FSM inputs or telemetry, so it's not exposed here.
 */

#ifndef SENSOR_BME280_H
#define SENSOR_BME280_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
	int16_t  temp_x100;     /* degC x100 */
	uint16_t humidity_x100; /* %RH x100  */
	bool     valid;
} bme280_reading_t;

/**
 * Initialize the BME280 over I2C0.
 * @return 0 on success, negative errno if the device is absent/not ready.
 */
int bme280_init(void);

/**
 * Fetch one sample (temperature + humidity).
 * @return 0 on success (reading->valid = true), negative errno on failure
 *         (reading->valid = false).
 */
int bme280_read(bme280_reading_t *reading);

#endif /* SENSOR_BME280_H */
