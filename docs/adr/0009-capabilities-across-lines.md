# ADR-0009: CAPABILITIES larger than one protocol line

- **Status:** Proposed (recommendation: option 1)
- **Date:** 2026-12-06
- **Deciders:** project owner

## Context
Protocol v0 ([ADR-0007](0007-device-protocol-v0-framing.md),
[DEVICE_PROTOCOL.md](../DEVICE_PROTOCOL.md)) limits a line to **512 bytes** of
JSON, so that a device can parse a line from one small fixed buffer.

Writing the v0 codec (Phase 2, P2-T1) showed that `CAPABILITIES`, as specified,
does not fit for most robots. Measured with the §4 example's fields:

| Message | 1 channel | 2 channels | 3 channels | 6 channels |
|---|---|---|---|---|
| `CAPABILITIES` | 322 B | 500 B | **678 B** | **1,212 B** |
| `STATUS` | | | | 434 B |
| `TELEMETRY` (5 fields) | | | | 315 B |

A board with more than two channels cannot describe itself. Every other
message fits for six channels. `backend/tests/test_protocol_json0.py`
(`test_capabilities_fit_two_channels_only`) pins this until it is decided.

## Options considered
1. **Continuation: several `CAPABILITIES` replies to one request.** Each carries
   some of the channels, with the same `re`; every reply but the last has
   `"more": true`. Device-level fields (`watchdog_ms`, `max_telemetry_hz`,
   `features`) go in the first reply. The host merges the `channels` lists
   until a reply without `more`.
   - Pro: works for any number of channels. The device streams one channel at
     a time, so its buffer stays at 512 bytes (good for small and 8-bit
     boards). The message shape doesn't change, only one optional field.
   - Con: the host has to collect several replies for one request, and the ACK
     timeout applies to the last one.
2. **Raise the line limit** to 1,536 or 2,048 bytes.
   - Pro: no protocol change other than the number.
   - Con: every device needs a bigger receive buffer, hard on an ATmega328
     (2 KB of RAM). It still caps the channel count, around 8 at 1,536.
3. **Per-channel queries:** `GET_CAPABILITIES {ch}` returns one channel;
   without `ch`, the device-level fields and the channel count.
   - Pro: small, simple replies.
   - Con: changes the meaning of `channels` in `CAPABILITIES`, and costs one
     round trip per channel at connect.
4. **Compact identical channels:** allow `"ch": [0, 1, 2, 3, 4, 5]` for channels
   that share capabilities.
   - Pro: typical boards (all channels alike) fit easily.
   - Con: a board with mixed channels can still overflow, so it's only a
     partial fix.

## Decision
**Proposed: option 1 (continuation with `more`).** It is the only option that
keeps the 512-byte buffer and scales to any channel count, and it adds a single
optional field. Nothing has been built on it yet: the v0 codec implements the
spec as written today, and FakeDevice tests use at most two channels until this
ADR is decided.

## Consequences (if accepted)
- DEVICE_PROTOCOL.md §3/§4: `CAPABILITIES` gains `more?: bool`; the handshake
  text says replies are merged until `more` is absent.
- P2-T1 codec: add the field (one line). P2-T3 FakeDevice: send one reply per
  channel. P2-T4 DeviceClient: collect replies by `re`.
- The Phase 4 conformance tool checks devices with three or more channels.

## Revisit if
A binary v1 encoding ([DEVICE_PROTOCOL.md §8](../DEVICE_PROTOCOL.md#8-v1-binary--future))
is adopted, since its frames could be larger.
