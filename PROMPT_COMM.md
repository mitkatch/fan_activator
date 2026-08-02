Task: Change basement\_fan\_01's CoAP telemetry packet format to match the

existing HVAC-Vibe wire protocol, so engine\_thread.py on the Pi can parse

and route it (same receiver used by the vibration sensor nodes).



Background: The Pi-side receiver (engine\_thread.py, not in this repo —

part of hvac-engine) expects every CoAP telemetry packet to start with a

fixed 26-byte header, followed by a type-specific body. Our current

basement\_fan\_01 telemetry payload does NOT follow this format and will

currently be dropped by the receiver (either as "too short" or "unknown

pkt\_type").



Required header format — burst\_header\_t, little-endian, 26 bytes total:



&#x20; struct burst\_header\_t {

&#x20;     uint8\_t  type;          // packet type, see below

&#x20;     uint8\_t  reserved;      // pad byte, always 0

&#x20;     uint16\_t seq;           // monotonic packet counter, increments each send

&#x20;     uint16\_t sample\_count;  // number of samples this packet represents

&#x20;                              // (fan node: can be 1, or ticks-since-last-report,

&#x20;                              // your choice — just document it)

&#x20;     uint32\_t timestamp\_ms;  // k\_uptime\_get\_32() at time of send

&#x20;     char     name\[16];      // ASCII node name, NUL-padded, e.g.

&#x20;                              // "basement\_fan\_01" (fits in 16 bytes incl.

&#x20;                              // implicit or explicit NUL)

&#x20; };

&#x20; // Python struct format equivalent: "<BBHHI16s"



This header must be immediately followed by a type-specific body (packed,

no padding, little-endian) in the same CoAP POST payload.



Packet type: use PKT\_TYPE\_FAN\_STATUS = 0x06 (currently unused — existing

types are 0x01 TIME\_STATS, 0x03 ENV, 0x04 FFT\_STATS, 0x05 SPECTRUM, all

used by the unrelated vibration sensor nodes, don't touch those).



Body for PKT\_TYPE\_FAN\_STATUS (define as fan\_status\_t), packed struct:



&#x20; struct fan\_status\_t {

&#x20;     int16\_t  temp\_c\_x100;             // current temp, °C \* 100

&#x20;     uint16\_t hum\_pct\_x100;            // current humidity, % \* 100

&#x20;     int16\_t  baseline\_temp\_c\_x100;    // active hourly baseline temp

&#x20;     uint16\_t baseline\_hum\_pct\_x100;   // active hourly baseline humidity

&#x20;     uint8\_t  relay\_state;             // 0 = off, 1 = on

&#x20;     uint8\_t  trigger\_reason;          // 0 = SCHEDULE, 1 = TEMP\_OVERRIDE,

&#x20;                                        // 2 = HUMIDITY\_OVERRIDE

&#x20;     uint16\_t fan\_seconds\_this\_hour;   // cumulative relay-on seconds,

&#x20;                                        // resets at top of hour

&#x20; };

&#x20; // Total body size: 12 bytes — fixed, no padding (ensure struct packing

&#x20; // attribute / #pragma pack matches this, or build the byte buffer

&#x20; // manually field-by-field to avoid compiler-inserted padding)



Full CoAP POST payload = burst\_header\_t (26 bytes) + fan\_status\_t (12 bytes)

= 38 bytes total, sent as the raw payload (after CoAP option/token

overhead, which the transport layer already handles correctly — don't

change anything about how the CoAP packet itself is framed, only the

payload content).



What to change:

1\. Find wherever the current fan telemetry struct/payload is built (likely

&#x20;  in a file like telemetry.c, thread\_report.c, or similar — inspect the

&#x20;  repo to find it) and replace it with the burst\_header\_t + fan\_status\_t

&#x20;  layout above.

2\. Ensure `seq` increments on every send (monotonic counter, wraps at

&#x20;  uint16 max — that's fine, same as the vibration nodes).

3\. Ensure `name` field is populated with "basement\_fan\_01" every send —

&#x20;  this is critical, since the Pi identifies nodes by this field first,

&#x20;  before falling back to Thread RLOC-based identification which is

&#x20;  unstable across rejoins.

4\. Use k\_uptime\_get\_32() for timestamp\_ms, matching the existing pattern

&#x20;  used elsewhere in this codebase for the CoAP transport (if

&#x20;  thread\_net.c or similar already has a helper for this, reuse it).

5\. Fixed-point conversion: multiply float temp/humidity readings by 100

&#x20;  and cast to the signed/unsigned 16-bit types shown above before

&#x20;  packing — don't send raw floats over the wire.

6\. Double check struct packing/alignment — use \_\_attribute\_\_((packed))

&#x20;  or equivalent, or manually serialize field-by-field into a byte

&#x20;  buffer, to guarantee no compiler-inserted padding changes the 38-byte

&#x20;  total. A mismatch here will cause the Pi-side parser to misread every

&#x20;  field.

7\. Keep sending on the same CoAP resource path (/telemetry) and same

&#x20;  POST/NON semantics as before — only the payload contents change, not

&#x20;  the transport.



After this change, verify by testing (either with a bench multimeter/

console trace of raw bytes, or coordinating with the Pi side once

PKT\_TYPE\_FAN\_STATUS = 0x06 has been added to engine\_thread.py to match)

that the 38-byte payload round-trips correctly.

