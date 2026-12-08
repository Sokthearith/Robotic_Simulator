# ADR-0026: RC servo and encoder-only channel types

- **Status:** Accepted. The enable rule for servos: **by the owner** (2026-12-08, a
  SAFETY.md rule change). The rest: by delegation (coordinator, 2026-12-08); the owner may overrule
- **Date:** 2026-12-08
- **Deciders:** project owner (the enable rule), coordinator by delegation (the rest)

## Context
v7.4 drives hobby RC servos straight from an MCU pin (DCLabRobot 0.4.0)
and allows joints that are only measured ("encoder only"). An RC servo has
no feedback the board can read: the first pulse after enable makes it jump
to the commanded angle at its own speed. An encoder-only joint has no
motor at all.

## Options considered
1. **Leave both out.** Con: no parity; cheap desktop arms use servos.
2. **Two new motor types**: `rc_servo` (settings `min_us`, `max_us`,
   `range`, `park`) and `none` (encoder only), in `CAPABILITIES` and
   `CONFIGURE_JOINT`, with the safety rules below.

## Decision
Option 2.
- **`none` (encoder only):** the channel reports `pos`, never moves;
  `ENABLE` for it is refused (`NACK NO_MOTOR`), and `hw.enable` leaves it
  out with a note. The app shows the joint as measured and offers no jog.
- **`rc_servo`:** a `HobbyServo` motor and a `PassThrough` controller on
  the device; no pulses while disabled; the reported `pos` is the
  commanded angle (marked `commanded` in `CAPABILITIES`), so there is no
  following-error check unless a joint encoder is added
  ([ADR-0025](0025-dual-encoders-per-joint.md)); servo power never from the MCU (the catalog and wiring check say so).
- **Enable (owner decision, 2026-12-08):** servos are allowed with a
  warning. Before *Enable motors*, a dialog names each servo joint that
  will jump and the angle it jumps to (its saved **park angle**), and the
  user confirms **every time**. The backend refuses `hw.enable` without
  that confirmation (`CONFIRM_NEEDED`, `details`: the servo joints and
  their park angles). After enable the servo moves from its park angle
  under the 25 % speed cap (rule 9).
- **Servos count as homed** (owner decision): a servo's position is the
  commanded one, so rule 8's homing requirement doesn't apply to it.
- SAFETY.md gains this as rule 12 and a note in rule 8, written by the
  task that implements servos (P7-T20).

## Consequences
- Servo and encoder-only joints can be set up, simulated on FakeDevice and generated into sketches.
- The park angle lives in the profile and must be within the joint's limits.
- Follow-up: P7-T19, P7-T20, P7-T21, P7-T22.

## Revisit if
A servo with position feedback (a fourth wire, or a smart serial servo) is asked for.
