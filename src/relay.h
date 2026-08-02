/*
 * relay.h — SRD-05VDC-SL-C relay GPIO driver (basement ventilation fan)
 *
 * Single GPIO output, defined in the board overlay under the "zephyr,user"
 * node (relay-gpios). Polarity is deliberately not baked into devicetree —
 * see CONFIG_FAN_RELAY_GPIO_ACTIVE_LOW (Kconfig) and relay.c.
 */

#ifndef RELAY_H
#define RELAY_H

#include <stdbool.h>

/**
 * Configure the relay GPIO as an output and drive it to the logical-OFF
 * level immediately (fail-safe: relay OFF / fan OFF on boot, reset, or
 * brownout — never defaults to ON).
 *
 * @return 0 on success, negative errno on failure (e.g. GPIO device not ready).
 */
int relay_init(void);

/** Drive the relay to the given logical state (true = ON / fan running). */
void relay_set(bool on);

/** Current logical relay state, as last set via relay_set() (or OFF before init). */
bool relay_get(void);

#endif /* RELAY_H */
