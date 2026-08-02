/*
 * thread.c — Thread network transport
 *
 * Responsibilities:
 *   1. Configure the SAME hardcoded dataset as the sibling HVAC-Vibe sensor
 *      nodes (hvac-vibration-monitor/src/thread.c) so this node joins the
 *      SAME Thread mesh. The mesh-local prefix is hardcoded alongside the
 *      rest of the credentials for the same reason documented there: the
 *      OTBR reconstructs our RLOC source address from IPHC SAM=11 using its
 *      own mesh-local prefix, and a mismatch produces "Bad UDP checksum".
 *   2. Start the OpenThread stack (manual start) and its CoAP module.
 *   3. thread_report_status(): send one fan_status_t as a CoAP NON POST to
 *      the shared "telemetry" resource at the Pi Leader's RLOC, via
 *      OpenThread's native CoAP API — this is what PROMPT.md's
 *      "otUdpSend() to Pi Leader RLOC, not zsock_sendto()" requirement
 *      means in practice: OT's CoAP module sends over OT's own UDP/IP
 *      stack bound to the Thread netif, so the checksum pseudo-header uses
 *      the same ML-EID/RLOC source address throughout, sidestepping the
 *      zsock_sendto() checksum bug entirely (rather than calling the raw
 *      otUdpSend() API directly and reimplementing CoAP framing by hand).
 *   4. Register and serve the CoAP-writable "override" resource (PUT),
 *      independent of the autonomous FSM — see fsm.c's fan_fsm_set_override().
 *
 * Credentials are hardcoded for v1, same as the sibling project.
 */

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/openthread.h>
#include <string.h>

#include <openthread/coap.h>
#include <openthread/instance.h>
#include <openthread/thread.h>
#include <openthread/dataset.h>
#include <openthread/ip6.h>

#include "thread.h"
#include "fsm.h"

LOG_MODULE_REGISTER(thread_net, LOG_LEVEL_INF);

/* ── Hardcoded network credentials — IDENTICAL to hvac-vibration-monitor/
 * src/thread.c so this node joins the same mesh. Re-extract with
 * `sudo ot-ctl dataset active` on the Pi border router if these ever
 * change; keep this file in lockstep with the sibling project's copy. ── */
#define THREAD_CHANNEL       23
#define THREAD_PANID         0xC442
#define THREAD_NETWORK_NAME  "OpenThread-c442"

/* 128-bit network key: 24e1e449d9baa91d981a292c158c8fbd */
static const uint8_t k_network_key[OT_NETWORK_KEY_SIZE] = {
	0x24, 0xe1, 0xe4, 0x49, 0xd9, 0xba, 0xa9, 0x1d,
	0x98, 0x1a, 0x29, 0x2c, 0x15, 0x8c, 0x8f, 0xbd
};

/* 64-bit extended PAN ID: e3d0d38fad236397 */
static const uint8_t k_ext_pan_id[OT_EXT_PAN_ID_SIZE] = {
	0xe3, 0xd0, 0xd3, 0x8f, 0xad, 0x23, 0x63, 0x97
};

/* 64-bit mesh-local prefix: fd42:46fb:fcc2:f867::/64 — must match the
 * OTBR's active dataset exactly (see file header). */
static const uint8_t k_mesh_local_prefix[OT_IP6_PREFIX_SIZE] = {
	0xfd, 0x42, 0x46, 0xfb, 0xfc, 0xc2, 0xf8, 0x67
};

/* ── CoAP target / resources ─────────────────────────────────────── */
#define COAP_PORT              5683
#define COAP_RESOURCE_REPORT   "telemetry"
#define COAP_RESOURCE_OVERRIDE "override"

/* ── Wire structs (see thread.h for the documented layout) ─────────── */
typedef struct {
	uint8_t  type;
	uint8_t  reserved;
	uint16_t seq;
	uint16_t sample_count;
	uint32_t timestamp_ms;
	char     name[16];
} __packed fan_header_t; /* 26 bytes */

typedef struct {
	int16_t  temp_c_x100;
	uint16_t hum_pct_x100;
	int16_t  baseline_temp_c_x100;
	uint16_t baseline_hum_pct_x100;
	uint8_t  relay_state;
	uint8_t  trigger_reason;
	uint16_t fan_seconds_this_hour;
} __packed fan_report_body_t; /* 12 bytes */

/* Enforced at compile time per PROMPT_COMM.md point 6 — a mismatch here
 * would make the Pi-side parser misread every field, silently. */
BUILD_ASSERT(sizeof(fan_header_t) == 26, "fan_header_t must be exactly 26 bytes");
BUILD_ASSERT(sizeof(fan_report_body_t) == 12, "fan_report_body_t must be exactly 12 bytes");

#define BODY_BUF_MAX (sizeof(fan_header_t) + sizeof(fan_report_body_t)) /* 38 bytes */

/* ── Module state ────────────────────────────────────────────────── */
static bool s_coap_started;
static uint16_t s_seq;
static bool s_connected;

static struct openthread_state_changed_callback s_state_cb;

static const char *role_name(otDeviceRole role)
{
	switch (role) {
	case OT_DEVICE_ROLE_DISABLED: return "disabled";
	case OT_DEVICE_ROLE_DETACHED: return "detached";
	case OT_DEVICE_ROLE_CHILD:    return "child";
	case OT_DEVICE_ROLE_ROUTER:   return "router";
	case OT_DEVICE_ROLE_LEADER:   return "leader";
	default:                      return "unknown";
	}
}

/* ── Role-change callback (runs on the OpenThread thread) ──────────
 *
 * Registered WITHOUT replacing Zephyr's internal ot_state_changed_handler
 * (openthread.c) — that handler manages net_if dormant state and IPv6
 * address tracking; calling otSetStateChangedCallback() directly instead
 * of this registration API would silently overwrite it. Same pattern as
 * hvac-vibration-monitor/src/thread.c and vibe-router/src/main.c.
 * ────────────────────────────────────────────────────────────────── */
static void ot_state_changed(otChangedFlags flags, void *context)
{
	ARG_UNUSED(context);

	if (!(flags & OT_CHANGED_THREAD_ROLE)) {
		return;
	}

	otDeviceRole role = otThreadGetDeviceRole(openthread_get_default_instance());
	bool connected = (role != OT_DEVICE_ROLE_DETACHED &&
			  role != OT_DEVICE_ROLE_DISABLED);

	if (connected == s_connected) {
		return;
	}
	s_connected = connected;

	LOG_INF("Thread role -> %s (%s)", role_name(role),
		connected ? "connected" : "detached");
}

/* ── Dataset configuration (identical to sibling project) ──────────── */
static int configure_dataset(otInstance *instance)
{
	otOperationalDataset ds = { 0 };

	ds.mActiveTimestamp.mSeconds             = 1;
	ds.mComponents.mIsActiveTimestampPresent = true;

	ds.mChannel                              = THREAD_CHANNEL;
	ds.mComponents.mIsChannelPresent         = true;

	ds.mPanId                                = THREAD_PANID;
	ds.mComponents.mIsPanIdPresent           = true;

	memcpy(ds.mNetworkKey.m8, k_network_key, OT_NETWORK_KEY_SIZE);
	ds.mComponents.mIsNetworkKeyPresent      = true;

	memcpy(ds.mExtendedPanId.m8, k_ext_pan_id, OT_EXT_PAN_ID_SIZE);
	ds.mComponents.mIsExtendedPanIdPresent   = true;

	size_t name_len = strlen(THREAD_NETWORK_NAME);
	memcpy(ds.mNetworkName.m8, THREAD_NETWORK_NAME, name_len + 1);
	ds.mComponents.mIsNetworkNamePresent     = true;

	memcpy(ds.mMeshLocalPrefix.m8, k_mesh_local_prefix, OT_IP6_PREFIX_SIZE);
	ds.mComponents.mIsMeshLocalPrefixPresent = true;

	otError ot_err = otDatasetSetActive(instance, &ds);
	if (ot_err != OT_ERROR_NONE) {
		LOG_ERR("otDatasetSetActive failed: %d", ot_err);
		return -EIO;
	}

	return 0;
}

/* ── CoAP "override" resource — CoAP-writable manual override ──────
 *
 * PUT (or POST) with a single-byte payload: 0=AUTO, 1=FORCE_ON, 2=FORCE_OFF
 * (fan_override_t). Independent of the autonomous FSM — just updates the
 * override flag that fan_fsm_tick() checks first, every tick.
 *
 * Responds with a piggybacked ACK (2.04 Changed) for CONFIRMABLE requests;
 * NON requests are treated as fire-and-forget, same as outbound telemetry.
 * ────────────────────────────────────────────────────────────────── */
static void override_request_handler(void *context, otMessage *message,
				     const otMessageInfo *message_info)
{
	ARG_UNUSED(context);

	otCoapCode code = otCoapMessageGetCode(message);
	if (code != OT_COAP_CODE_PUT && code != OT_COAP_CODE_POST) {
		LOG_WRN("override: unexpected CoAP code 0x%02x", code);
		return;
	}

	uint16_t offset    = otMessageGetOffset(message);
	uint16_t remaining = otMessageGetLength(message) - offset;
	if (remaining < 1) {
		LOG_WRN("override: empty payload");
		return;
	}

	uint8_t value = FAN_OVERRIDE_AUTO;
	otMessageRead(message, offset, &value, 1);

	if (value > FAN_OVERRIDE_FORCE_OFF) {
		LOG_WRN("override: invalid value %u", value);
		return;
	}

	fan_fsm_set_override((fan_override_t)value);
	LOG_INF("override: set to %u via CoAP", value);

	if (otCoapMessageGetType(message) != OT_COAP_TYPE_CONFIRMABLE) {
		return;
	}

	otInstance *ot = openthread_get_default_instance();
	otMessage *response = otCoapNewMessage(ot, NULL);
	if (!response) {
		LOG_ERR("override: no message buffer for response");
		return;
	}

	otError ot_err = otCoapMessageInitResponse(response, message,
						   OT_COAP_TYPE_ACKNOWLEDGMENT,
						   OT_COAP_CODE_CHANGED);
	if (ot_err != OT_ERROR_NONE) {
		LOG_ERR("override: init response failed: %d", ot_err);
		otMessageFree(response);
		return;
	}

	ot_err = otCoapSendResponse(ot, response, message_info);
	if (ot_err != OT_ERROR_NONE) {
		LOG_ERR("override: send response failed: %d", ot_err);
		otMessageFree(response);
	}
}

static otCoapResource s_override_resource = {
	.mUriPath = COAP_RESOURCE_OVERRIDE,
	.mHandler = override_request_handler,
	.mContext = NULL,
	.mNext    = NULL,
};

/* ── Start OT CoAP — called once at init ─────────────────────────── */
static int start_ot_coap(otInstance *ot)
{
	if (s_coap_started) {
		return 0;
	}

	otError err = otCoapStart(ot, COAP_PORT);
	if (err != OT_ERROR_NONE) {
		LOG_ERR("otCoapStart failed: %d", err);
		return -EIO;
	}

	otCoapAddResource(ot, &s_override_resource);

	s_coap_started = true;
	return 0;
}

/* ── Public API ──────────────────────────────────────────────────── */

int thread_init(void)
{
	otInstance *ot_instance = openthread_get_default_instance();

	/*
	 * Register before enabling the Thread stack below, so the very first
	 * role transition (disabled -> detached -> ...) is never missed.
	 */
	s_state_cb.otCallback = ot_state_changed;
	s_state_cb.user_data  = NULL;
	openthread_state_changed_callback_register(&s_state_cb);

	openthread_mutex_lock();

	int err = configure_dataset(ot_instance);
	if (err) {
		openthread_mutex_unlock();
		return err;
	}

	err = start_ot_coap(ot_instance);
	if (err) {
		openthread_mutex_unlock();
		return err;
	}

	otIp6SetEnabled(ot_instance, true);
	otThreadSetEnabled(ot_instance, true);

	openthread_mutex_unlock();

	LOG_INF("Thread stack started - ch=%d PAN=0x%04X net=\"%s\", CoAP resources: "
		"POST/%s (report), PUT/%s (override)",
		THREAD_CHANNEL, THREAD_PANID, THREAD_NETWORK_NAME,
		COAP_RESOURCE_REPORT, COAP_RESOURCE_OVERRIDE);
	return 0;
}

bool thread_is_connected(void)
{
	return s_connected;
}

int thread_report_status(const fan_status_t *status)
{
	otInstance   *ot = openthread_get_default_instance();
	otIp6Address  leader_rloc;

	openthread_mutex_lock();
	otError ot_err = otThreadGetLeaderRloc(ot, &leader_rloc);
	openthread_mutex_unlock();

	if (ot_err != OT_ERROR_NONE) {
		LOG_ERR("otThreadGetLeaderRloc: %d", ot_err);
		return -ENETDOWN;
	}

	fan_header_t hdr = {
		.type         = PKT_TYPE_FAN_STATUS,
		.reserved     = 0,
		.seq          = s_seq++,
		.sample_count = 1, /* one status snapshot per report, not a burst */
		.timestamp_ms = k_uptime_get_32(),
	};
	strncpy(hdr.name, CONFIG_FAN_NODE_NAME, sizeof(hdr.name) - 1);
	hdr.name[sizeof(hdr.name) - 1] = '\0';

	fan_report_body_t body = {
		.temp_c_x100           = status->temp_x100,
		.hum_pct_x100          = status->humidity_x100,
		.baseline_temp_c_x100  = status->baseline_temp_x100,
		.baseline_hum_pct_x100 = status->baseline_humidity_x100,
		.relay_state           = status->relay_on ? 1 : 0,
		.trigger_reason        = (uint8_t)status->trigger_reason,
		.fan_seconds_this_hour = (uint16_t)status->fan_on_seconds_this_hour,
	};

	uint8_t payload[BODY_BUF_MAX];
	memcpy(payload, &hdr, sizeof(hdr));
	memcpy(payload + sizeof(hdr), &body, sizeof(body));
	uint16_t plen = sizeof(hdr) + sizeof(body);

	openthread_mutex_lock();

	otMessage *msg = otCoapNewMessage(ot, NULL);
	if (!msg) {
		openthread_mutex_unlock();
		LOG_ERR("no OT message buffers");
		return -ENOMEM;
	}

	otCoapMessageInit(msg, OT_COAP_TYPE_NON_CONFIRMABLE, OT_COAP_CODE_POST);

	ot_err = otCoapMessageAppendUriPathOptions(msg, COAP_RESOURCE_REPORT);
	if (ot_err != OT_ERROR_NONE) {
		LOG_ERR("CoAP URI option: %d", ot_err);
		otMessageFree(msg);
		openthread_mutex_unlock();
		return -EIO;
	}

	ot_err = otCoapMessageSetPayloadMarker(msg);
	if (ot_err != OT_ERROR_NONE) {
		otMessageFree(msg);
		openthread_mutex_unlock();
		return -EIO;
	}

	ot_err = otMessageAppend(msg, payload, plen);
	if (ot_err != OT_ERROR_NONE) {
		LOG_ERR("otMessageAppend: %d", ot_err);
		otMessageFree(msg);
		openthread_mutex_unlock();
		return -EIO;
	}

	otMessageInfo info;
	memset(&info, 0, sizeof(info));
	memcpy(&info.mPeerAddr, &leader_rloc, sizeof(leader_rloc));
	info.mPeerPort = COAP_PORT;

	/* otCoapSendRequest takes ownership of msg regardless of outcome */
	ot_err = otCoapSendRequest(ot, msg, &info, NULL, NULL);

	openthread_mutex_unlock();

	if (ot_err != OT_ERROR_NONE) {
		LOG_ERR("otCoapSendRequest: %d", ot_err);
		return -EIO;
	}

	LOG_DBG("TX seq=%u ts=%ums payload=%u temp=%d hum=%u relay=%u reason=%u",
		hdr.seq, hdr.timestamp_ms, plen,
		status->temp_x100, status->humidity_x100,
		status->relay_on, status->trigger_reason);
	return 0;
}
