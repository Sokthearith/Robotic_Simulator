# ADR-0025: Two encoders per joint (motor and joint side)

- **Status:** Accepted by delegation (coordinator, 2026-12-08); the owner may overrule
- **Date:** 2026-12-08
- **Deciders:** coordinator, by the owner's delegation for Phase 7

## Context
v7.4 reads a motor-side encoder and a joint-side encoder per joint, picks
which one the PID follows, and compares them in the motor lab (backlash,
drift, gear-ratio check) and the calibration wizard (gear ratio measured,
reversed encoders found). Our protocol v0 has one `encoder` in
`CONFIGURE_JOINT` and one `pos` in `TELEMETRY`.

## Options considered
1. **A second channel, encoder-only, mapped as the joint's sensor.**
   - Pro: no new message fields. Con: the PID on the device can't follow
     another channel's encoder; two channels per joint in every mapping.
2. **Additive fields on the same channel**: `CONFIGURE_JOINT` gains
   `encoder2: {type, cpr?, ratio?, invert?}` and `pid_source: "motor" | "joint"`;
   `TELEMETRY` gains the field `pos2` (joint-encoder position in channel
   units); `CAPABILITIES` lists `dual_encoder` in `features` and the
   second encoder's types; `bin1` gets a layout with `pos2`.

## Decision
Option 2, additive in v0 and `bin1`. Without `encoder2` a channel
behaves exactly as before. With it:
- `pos` is the position the PID follows (`pid_source`), `pos2` the other one;
  the host knows which is which from what it sent.
- The following-error check (SAFETY.md rule 6) uses the followed encoder.
- `HardwareJoints` reports the **joint encoder** as the joint's position
  when there is one (what the 3D model shows), the other in telemetry.
- An ODrive channel can only follow the ODrive's own encoder: `pid_source:
  joint` is refused there (`NOT_SUPPORTED`); `pos2` still reports an
  ESP32-read joint encoder.
- An absolute joint encoder with a `zero_offset` counts as homed (the
  SAFETY.md rule 8 exemption that already exists).
- The profile's channel gains `encoder2` and `pid_source` (`hardware-profile/0.2`).

## Consequences
- The motor lab's encoder compare and the calibration's measured gear
  ratio become possible.
- Firmware RAM grows per channel; on the Mega (4 bytes of headroom) the
  feature is behind `ROBOSIM_DUAL_ENCODER` (off there).
- Follow-up: P7-T19 (host codec, FakeDevice), P7-T20 (session), P7-T21 (firmware).

## Revisit if
A joint needs three sensors, or a drive that can follow an external encoder over CAN appears.
