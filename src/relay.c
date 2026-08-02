/*
 * relay.c — SRD-05VDC-SL-C relay GPIO driver
 *
 * The devicetree pin (zephyr,user / relay-gpios, see boards/xiao_ble.overlay)
 * is declared plain active-high (flags = 0). CONFIG_FAN_RELAY_GPIO_ACTIVE_LOW
 * does the logical->physical inversion here in software, so the relay's
 * actual trigger polarity — which varies between SRD-05VDC-SL-C boards/
 * vendors and must be verified on the bench — is a single Kconfig flip
 * instead of a devicetree edit + rebuild of the overlay.
 */

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>

#include "relay.h"

LOG_MODULE_REGISTER(relay, LOG_LEVEL_INF);

#define RELAY_NODE DT_PATH(zephyr_user)

static const struct gpio_dt_spec relay_gpio =
	GPIO_DT_SPEC_GET(RELAY_NODE, relay_gpios);

static bool relay_state;

/* Physical pin level for a given logical state, honoring the polarity Kconfig. */
static inline int phys_level(bool logical_on)
{
	bool active_low = IS_ENABLED(CONFIG_FAN_RELAY_GPIO_ACTIVE_LOW);
	bool level_high  = logical_on ^ active_low;
	return level_high ? 1 : 0;
}

int relay_init(void)
{
	if (!gpio_is_ready_dt(&relay_gpio)) {
		LOG_ERR("Relay GPIO device not ready");
		return -ENODEV;
	}

	/*
	 * Configure as output and set the OFF level as part of the same call
	 * (GPIO_OUTPUT_INIT_LOW/HIGH), rather than configure-then-set, so
	 * there is no window where the pin is an output at an undefined or
	 * wrong level. Fail-safe requirement: relay OFF (fan OFF) on boot.
	 */
	int off_level = phys_level(false);
	gpio_flags_t flags = GPIO_OUTPUT |
		(off_level ? GPIO_OUTPUT_INIT_HIGH : GPIO_OUTPUT_INIT_LOW);

	int err = gpio_pin_configure_dt(&relay_gpio, flags);
	if (err) {
		LOG_ERR("Relay GPIO configure failed (%d)", err);
		return err;
	}

	relay_state = false;
	LOG_INF("Relay initialized — OFF (active_%s)",
		IS_ENABLED(CONFIG_FAN_RELAY_GPIO_ACTIVE_LOW) ? "low" : "high");
	return 0;
}

void relay_set(bool on)
{
	if (on == relay_state) {
		return;
	}

	int err = gpio_pin_set_dt(&relay_gpio, phys_level(on));
	if (err) {
		LOG_ERR("Relay GPIO set failed (%d)", err);
		return;
	}

	relay_state = on;
	LOG_INF("Relay -> %s", on ? "ON" : "OFF");
}

bool relay_get(void)
{
	return relay_state;
}
