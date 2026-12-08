# ADR-0020: Binary protocol v1: COBS frames, fixed structs for the fast messages

- **Status:** Accepted by delegation (owner, 2026-12-08); the owner may overrule
- **Date:** 2026-12-08
- **Deciders:** window 1 (coordinator), under the owner's delegation of 2026-12-08

## Context
[ADR-0007](0007-device-protocol-v0-framing.md) chose JSON lines + CRC-16 for
protocol v0 and kept a binary v1 for later, with the same message model.
Decision 6 of [PLAN-phase-5.md](../PLAN-phase-5.md) made v1 depend on a
measurement: v1 goes into Phase 6 only if v0 can't carry **500 Hz × 2
channels × `pos`, `vel`, `err`** in at most 50 % of a 921,600 baud link.

P5-T9 measured it (`tools/measure_bandwidth.py`, DEVICE_PROTOCOL.md §8):

| | Bytes per `TELEMETRY` line | At 500 Hz | Share of 92,160 bytes/s |
|---|---|---|---|
| v0, worst case (`s` = 65535, 12-digit `t_us`, 10-character values) | 135 | 67,500 bytes/s | **73 %** |
| v0, real lines from `native_device` (2 channels moving at 1–5 rad/s) | 116 at most | 58,000 bytes/s | **63 %** |

Both are over the 50 % rule, so v1 is now Phase 6 work. Constraints:

- **The message model doesn't change** (ADR-0007): same types, fields, units,
  sequence numbers, ACK/NACK, faults and watchdog. Only the encoding does.
- **Safety is never weaker than v0** ([SAFETY.md](../SAFETY.md) is not
  changed): `STOP` and `ESTOP` keep their meaning and acknowledgement, the
  watchdog keeps its timing, and every frame has the same CRC-16.
- **Small boards:** the Arduino Mega build uses 74.3 % of its 8 KB of RAM
  (P5-T9); the Phase 4 limit is 75 %.
- **No new dependency** on the device; none in the backend if avoidable.
- The browser never sees the device encoding (it gets `hw.telemetry`), so
  the WebSocket API and the frontend don't change.

## Options considered

Each estimate is for one `TELEMETRY` frame with 2 channels × 3 fields,
`t_us` as 8 bytes, values as float32, a 4-byte header
`[ver][type][seq u16]`, a 2-byte CRC, 1 byte of COBS overhead and the
`0x00` delimiter.

1. **CBOR for every message**, in COBS frames (ADR-0007's first idea).
   ≈ 50–58 bytes a frame → 25,000–29,000 bytes/s, **27–31 %** at 500 Hz.
   One generic encoder for every message, but a CBOR library on the device
   (flash and RAM on the Mega) and a new Python dependency (`cbor2`) or a
   hand-written codec; map keys still cost bytes in every frame.
2. **Fixed little-endian structs for every message**, in COBS frames.
   40 bytes a frame → 20,000 bytes/s, **21.7 %**. Smallest, but every one of
   the ~25 message types needs a hand-made layout on both sides, and
   variable messages (`CAPABILITIES`, `CONFIGURE_JOINT`, `HELLO_ACK`) are
   awkward as structs.
3. **Hybrid: COBS frames for everything; fixed structs for the fast
   messages; the v0 JSON body for the rest.** The fast messages are the ones
   sent at rate: `TELEMETRY`, `SET_POSITION`, `SET_VELOCITY`, `HEARTBEAT`,
   `ACK`, `STOP`, `ESTOP`. Every other message (handshake, capabilities,
   configuration, faults, `SET_GAINS`…) carries its v0 JSON object, minus
   `v`, `s` and `t`, which are in the frame header. `TELEMETRY` is the same
   40 bytes as option 2 (**21.7 %**), and the device reuses its v0 JSON
   scanner for the slow messages, so it adds only COBS and a few structs.
4. **Stay on v0 and squeeze it**: fewer decimals, a shorter `t_us`, or a
   faster UART (2 Mbaud). Fewer decimals changes the meaning of values; a
   shorter line still needs ≈ 95 bytes (≈ 52 %); 2 Mbaud isn't available on
   every USB-serial bridge. Doesn't reach the target.

## Decision
**Option 3.** Protocol v1, encoding name `bin1`:

- **Frame:** `COBS([ver = 1][type u8][seq u16][payload…][CRC-16 u16])` then
  `0x00`. Little-endian. The CRC is v0's CRC-16/CCITT-FALSE (poly 0x1021,
  init 0xFFFF) over `ver` to the end of the payload. At most 512 decoded
  bytes, as in v0. A frame with a bad CRC, a bad COBS code, a wrong length
  for its type or an unknown type is dropped and counted by reason, as in v0.
- **Fast messages** have fixed layouts (values float32, `t_us` u64, `ch`
  u8, `re` u16). A `TELEMETRY` payload is `t_us` then one float32 per
  channel × field, in the order of the last `SET_TELEMETRY`; its length
  must match. P6-T12 fixes the type ids and layouts in DEVICE_PROTOCOL.md §8,
  with shared test vectors, before any firmware is written.
- **Slow messages** have a type id too, and carry their v0 JSON object
  without `v`, `s` and `t` (the header has them).
- **Negotiation:** the session always starts in v0. A device that speaks v1
  lists it in `HELLO_ACK`: `encodings: ["json0", "bin1"]`. The host sends a
  new v0 message `SET_ENCODING {"encoding": "bin1"}`; the device answers
  `ACK` **in v0**, then both sides switch. `NACK` or no answer: the host
  stays on v0. The backend uses `bin1` when offered unless the user turns it
  off (a debugging setting); its log decodes frames to the same message
  dicts, so traffic looks the same in either encoding.
- **Fallback to v0:** the device goes back to v0 on reset, on a new TCP
  connection, and when its watchdog fires. A host that loses sync just stops
  sending; within `watchdog_ms` every enabled channel does its `stop_mode`
  (as in v0), the device returns to v0, and a v0 `HELLO` starts a new
  session.
- **Safety:** `STOP` and `ESTOP` exist in both encodings with the same
  meaning and `ACK`. A device never accepts `bin1` motion before the
  `SET_ENCODING` `ACK`. Motion commands still pass every backend check in
  SAFETY.md before they are encoded; the encoding sits below the device
  client.
- **Boards opt in.** `bin1` is compiled in by default; a board too small for
  it builds with `ROBOSIM_BIN1=0` and lists only `json0`. The Mega build must
  stay at ≤ 75 % RAM either way.

Target: **500 Hz × 2 channels × `pos`, `vel`, `err` in ≤ 25 % of a 921,600
baud link** (the estimate is 21.7 %), measured by the same tool as v0.

## Amendments 2026-12-08

Decided by the coordinator (by the owner's delegation) while P6-T12 (PR #107)
and P6-T13 (PR #108) were built. They replace the Decision's text where they
differ. [DEVICE_PROTOCOL.md](../DEVICE_PROTOCOL.md) §8 has the full layouts.

- **A1. Setpoints are float64, telemetry float32.** `SET_POSITION` and
  `SET_VELOCITY` carry float64, so the device checks exactly the value the
  host sent against its limits (a float32 rounds `6.0000001` to `6.0`).
  Telemetry values stay float32.
- **A2. `TELEMETRY` carries its row length.** A `n u8` byte after `t_us`
  says how many values each row has, so a frame decodes on its own, even
  with a `SET_TELEMETRY` in flight. A 2 × 3 frame is **41 bytes**, not 40:
  22.2 % of 921,600 baud at 500 Hz (measured; the target stays ≤ 25 %).
- **A3. No separate `ESTOP` message.** The E-stop is reported by
  `FAULT ESTOP` (a JSON frame), as in v0. The fast messages are
  `TELEMETRY`, `SET_POSITION`, `SET_VELOCITY`, `HEARTBEAT`, `ACK` and `STOP`.
- **A4. Two more drop reasons:** `version` (`ver` isn't 1; answered with
  `NACK UNSUPPORTED_VERSION`) and `invalid` (right type, wrong fields;
  answered with `NACK INVALID`), next to `cobs`, `crc`, `length` and
  `unknown_type`.
- **A5. Connect order.** The backend sends `HELLO`, `GET_CAPABILITIES`,
  `STOP` (`disable`), `GET_STATUS`, `SET_TELEMETRY`, then `SET_ENCODING`.
  The `STOP` goes first, in v0 ([SAFETY.md](../SAFETY.md) rules 1 and 5),
  so it never waits behind a `SET_ENCODING` that may time out.
- **A6. A lost `SET_ENCODING` ACK.** With no answer, the device may have
  switched and lost its `ACK`. The host stays silent until the device's
  watchdog has returned it to v0 (1.5 × `watchdog_ms`), then says `HELLO`
  again in v0: a new session.

## Consequences
- The owner's ESP32 + ODrive bench can stream 2 joints at 500 Hz with room
  to spare; 7 channels × 5 fields (156 bytes a frame) fits at about 295 Hz in 50 %
  (v0: 99 Hz).
- The message model, the WebSocket API, the frontend and SAFETY.md don't
  change. The device protocol gains one message (`SET_ENCODING`) and one
  encoding; v0 devices keep working unchanged.
- v1 is harder to read in a plain serial monitor. Mitigations: the session
  starts in v0, `bin1` can be turned off, and the backend log shows decoded
  messages.
- Two encodings to keep in step. Mitigation: one set of test vectors
  (`tools/make_protocol_vectors.py`) checked by both the Python codec and
  the firmware's native tests, and the conformance suite run in both
  encodings.
- Follow-up work: P6-T12 (spec, Python codec, FakeDevice, host negotiation,
  vectors, measurement) and P6-T13 (firmware), in
  [PLAN-phase-6.md](../PLAN-phase-6.md) Step 7. A bench test on the owner's
  board (HT-22) stays with the owner.

## Revisit if
- The fast-message set turns out wrong (another message is sent at rate),
  or float32 isn't precise enough for some actuator (then use float64 for
  that field and re-measure).
- A board can't fit `bin1` and needs high-rate telemetry anyway.
- A future transport (CAN-FD, USB bulk) brings its own framing.
