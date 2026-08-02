Project: fan\_activator — Zephyr/OpenThread firmware for XIAO nRF52840



Context: This is a new sensor/actuator node joining an existing Thread mesh

network (project: HVAC-Vibe). Other nodes in this mesh are XIAO nRF52840

boards running Zephyr + OpenThread, reporting sensor telemetry via CoAP to

a Raspberry Pi border router/FastAPI backend. Follow the same CoAP

transport pattern, packet conventions, and OpenThread setup as the existing

HVAC-Vibe sensor nodes (MTD device, otUdpSend() to Pi Leader RLOC —

NOT zsock\_sendto(), which has a known checksum mismatch bug on this stack).



Hardware:

\- XIAO nRF52840 (non-sleepy, mains-powered via USB, no SED/power saving)

\- BME280 (temperature + humidity + pressure breakout, I2C)

\- SRD-05VDC-SL-C relay module, single GPIO output, controls a basement

&#x20; ventilation fan (mains AC on the switched side, isolated from MCU)

\- Node identity: "basement\_fan\_01" (used as device name / CoAP resource

&#x20; path / config.json key, matching how other nodes are keyed by name)



Behavior — relay activation FSM with three trigger sources:



States: SCHEDULED\_IDLE, SCHEDULED\_RUN, OVERRIDE\_ACTIVE, OVERRIDE\_COOLDOWN



1\. Scheduled run: relay ON for a configurable duration once per hour

&#x20;  (default 10 minutes), starting at top of hour.

2\. Environmental override: relay forced ON if current temperature exceeds

&#x20;  the hourly baseline by a configurable delta (default 4.0°C), OR current

&#x20;  humidity exceeds the hourly baseline by a configurable delta (default

&#x20;  5.0%). Override preempts/extends scheduled run — don't double-cycle

&#x20;  the relay if override triggers during a scheduled run.

3\. Hysteresis release: override clears when delta drops below a

&#x20;  configurable release margin (default temp delta 3.0°C, humidity delta

&#x20;  4.0%) — separate from the trigger threshold to avoid relay chatter.

4\. Cooldown: enforce a configurable minimum OFF time (default 2 minutes)

&#x20;  after any override release before the relay can re-trigger.

5\. Baseline reset: temperature and humidity baselines reset once per hour,

&#x20;  at the top of the hour, using the CURRENT sensor reading at that moment

&#x20;  (not the previous hour's baseline). On first boot, use an initial

&#x20;  baseline value from config (not a live reading, since the very first

&#x20;  reading may not represent a "resting" state) until the first natural

&#x20;  hourly reset occurs.



Configuration (prj.conf or a Kconfig-based config, matching whatever

pattern the existing HVAC-Vibe nodes use — inspect if unsure):

\- CONFIG\_FAN\_SCHEDULED\_RUN\_MINUTES (default 10)

\- CONFIG\_FAN\_TEMP\_TRIGGER\_DELTA\_X100 (default 400, i.e. 4.00°C, fixed-point)

\- CONFIG\_FAN\_HUMIDITY\_TRIGGER\_DELTA\_X100 (default 500, i.e. 5.00%)

\- CONFIG\_FAN\_TEMP\_RELEASE\_DELTA\_X100 (default 300)

\- CONFIG\_FAN\_HUMIDITY\_RELEASE\_DELTA\_X100 (default 400)

\- CONFIG\_FAN\_COOLDOWN\_SECONDS (default 120)

\- CONFIG\_FAN\_INITIAL\_BASELINE\_TEMP\_X100 (initial temp baseline, fixed-point)

\- CONFIG\_FAN\_INITIAL\_BASELINE\_HUMIDITY\_X100 (initial humidity baseline)

\- CONFIG\_FAN\_RELAY\_GPIO\_ACTIVE\_LOW (bool — SRD-05VDC-SL-C polarity, verify

&#x20; which polarity this specific module triggers on before hardcoding)



GPIO/Devicetree:

\- One GPIO output pin (devicetree overlay) driving the relay IN pin

\- Failure-safe default: relay OFF (fan off) on boot/reset/brownout —

&#x20; do not default to ON



CoAP reporting (matching existing HVAC-Vibe telemetry cadence/pattern):

Report each tick (align interval with existing sensor nodes' cadence

unless there's a reason to differ):

\- current temperature, current humidity (BME280 reading)

\- active baseline temp, active baseline humidity

\- relay state (on/off)

\- trigger reason enum: SCHEDULE, TEMP\_OVERRIDE, HUMIDITY\_OVERRIDE

\- cumulative fan-on seconds this hour (for dashboard/debugging)

Use fixed-point (x100) encoding for temp/humidity fields, consistent with

existing HVAC-Vibe packet conventions — inspect existing packet structs

before defining new ones, don't invent a new scaling convention.



Also implement:

\- A CoAP-writable resource for manual override (force relay on/off from

&#x20; the Pi side), independent of the autonomous FSM logic — FSM should

&#x20; check this flag first each tick before evaluating schedule/thresholds.



Deliverables:

\- Devicetree overlay for relay GPIO

\- fsm.c / fsm.h implementing the state machine above

\- Kconfig fragment for the tunables listed

\- CoAP client code for reporting (reuse/adapt existing HVAC-Vibe transport

&#x20; code if present in this workspace or reachable via git history)

\- prj.conf wiring it all together, non-SED (no CONFIG\_OPENTHREAD\_MTD\_SED)



Ask me before assuming BME280 driver setup, I2C pin assignment, or exact

CoAP resource path/port if these aren't obvious from context — don't guess

silently on hardware-specific details.

