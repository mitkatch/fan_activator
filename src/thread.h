/*
 * thread.h — Thread network transport (OpenThread + CoAP NON POST/PUT)
 *
 * Wire packet layout (little-endian) — matches PROMPT_COMM.md exactly, so
 * engine_thread.py (hvac-engine, not in this repo) can parse it: a fixed
 * 26-byte burst_header_t, immediately followed by a type-specific body, in
 * the same "telemetry" CoAP POST payload used by the vibration sensor nodes
 * (hvac-vibration-monitor/src/analysis.h has the burst_header_t this mirrors).
 *
 *   fan_header_t (26 B — byte-identical to engine_thread.py's burst_header_t,
 *                 Python struct format "<BBHHI16s")
 *     [0]      type          uint8   PKT_TYPE_FAN_STATUS (0x06)
 *     [1]      reserved      uint8   pad byte, always 0
 *     [2..3]   seq           uint16  monotonic report counter, wraps at
 *                                    uint16 max (same as vibration nodes)
 *     [4..5]   sample_count  uint16  samples this packet represents — always
 *                                    1 for this node (one status snapshot per
 *                                    report, not a burst of raw samples)
 *     [6..9]   timestamp_ms  uint32  k_uptime_get_32() at report time
 *     [10..25] name          char[16] CONFIG_FAN_NODE_NAME, NUL-padded —
 *                                    engine_thread.py identifies nodes by
 *                                    this field first, before falling back
 *                                    to Thread RLOC (unstable across rejoins)
 *
 *   fan_report_body_t (12 B — PROMPT_COMM.md's fan_status_t; named
 *                 fan_report_body_t here to avoid colliding with fsm.h's
 *                 fan_status_t, the FSM's own internal status snapshot —
 *                 byte layout matches the spec exactly, only the C
 *                 identifier differs)
 *     [0..1]   temp_c_x100            int16   current temp, degC x100
 *     [2..3]   hum_pct_x100           uint16  current humidity, %RH x100
 *     [4..5]   baseline_temp_c_x100   int16   active baseline, degC x100
 *     [6..7]   baseline_hum_pct_x100  uint16  active baseline, %RH x100
 *     [8]      relay_state            uint8   0/1
 *     [9]      trigger_reason         uint8   fan_trigger_reason_t — values
 *                                             0/1/2 (SCHEDULE/TEMP_OVERRIDE/
 *                                             HUMIDITY_OVERRIDE) are the
 *                                             backend-defined ones; 3/4
 *                                             (NONE/MANUAL) are this node's
 *                                             own extensions, placed after
 *                                             so they can't collide
 *     [10..11] fan_seconds_this_hour  uint16  cumulative relay-on seconds,
 *                                             resets at top of hour
 *
 * Total CoAP payload: 26 + 12 = 38 B -> well under one 802.15.4 frame, same
 * single-frame design goal as the vibration nodes' packets.
 *
 * PKT_TYPE_FAN_STATUS = 0x06 is specified by PROMPT_COMM.md as the next
 * free type after the vibration nodes' range (0x01 TIME_STATS, 0x03 ENV,
 * 0x04 FFT_STATS, 0x05 SPECTRUM — 0x02 is presumably RAW/legacy and also
 * not ours to touch).
 */

#ifndef THREAD_H
#define THREAD_H

#include <stdbool.h>
#include "fsm.h"

#define PKT_TYPE_FAN_STATUS  0x06

/**
 * Apply the (shared, hardcoded-for-v1) Thread mesh credentials — same
 * channel/PAN/network key/ext PAN ID/mesh-local prefix as the sibling
 * HVAC-Vibe sensor nodes, so this node joins the SAME mesh — start
 * OpenThread, and register the CoAP "override" resource handler.
 *
 * @return 0 on success, negative errno on failure.
 */
int thread_init(void);

/** True when the Thread role is Child or Router (network is usable). */
bool thread_is_connected(void);

/**
 * Send one fan_status_t snapshot as a single CoAP NON POST to the "telemetry"
 * resource at the Thread leader's RLOC, using OpenThread's native CoAP API
 * (bound to the Thread netif) — NOT zsock_sendto(), which has a known UDP
 * checksum mismatch on this stack (see thread.c for the mesh-local-prefix /
 * IPHC SAM=11 explanation carried over from the sibling project).
 *
 * @return 0 on success, negative errno on failure.
 */
int thread_report_status(const fan_status_t *status);

#endif /* THREAD_H */
