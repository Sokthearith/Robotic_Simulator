# ADR-0013: The step test goes through the normal motion path

- **Status:** Accepted by delegation (owner, 2026-12-08); the owner may overrule
- **Date:** 2026-12-08
- **Deciders:** window 1 (coordinator), by the owner's delegation for Phases 5–6

## Context
Phase 5 measures a joint's step response (rise time, overshoot, settling
time, steady-state error). `CAPABILITIES.features` reserves `step_test`. A
textbook step changes the controller's setpoint instantly. On our devices the
setpoint comes from a trajectory generator that respects `limits.vel` and
`limits.acc` from `CONFIGURE_JOINT` (SAFETY.md rule 2), and the backend caps
speed at 25 % after enable (rule 9), checks the target and the path for
collisions (rule 7), and limits a test move like `hw.jog` (5°, 5 mm).

## Options considered
1. **Device-side raw step:** a new message that feeds a step straight into
   the controller, bypassing the trajectory generator.
   - Pro: a true step; the response shows the loop alone.
   - Con: it bypasses the velocity and acceleration limits, which changes a
     SAFETY.md rule (not delegable); a protocol change; every port needs it.
2. **Backend-commanded step through the normal motion path:** `hw.step
   {joint, delta}` is a jog with recording: the same checks as `hw.jog`
   (motors enabled, ≤ 5° / 5 mm, limits, target and path collision, speed
   cap), `SET_POSITION` with `vel_max`, while the recorder captures the
   telemetry. Metrics are computed against the final target, and against
   the device's own setpoint (`pos + err`) for tracking error.
   - Pro: no protocol change, no SAFETY change, works on every device that
     streams `pos` (and `err` for tracking); the user raises `hw.speed` for a
     sharper step.
   - Con: the input is a limited ramp, not a pure step, so "overshoot"
     includes how well the loop follows the profile. Documented next to the
     numbers.

## Decision
Option 2. `step_test` in `features` stays reserved and unused; the backend
offers `hw.step` on any device that streams `pos`. The result reports the
input as it really was (the commanded ramp from the recording) next to the
metrics.

## Consequences
- Nothing new for the firmware or the ODrive channel (it follows its own
  trapezoidal trajectory, set by `limits`).
- A raw step for loop identification would need a new ADR and an owner
  decision on SAFETY.md rule 2.

## Revisit if
The owner wants loop-only identification on the bench, with the motor off the
mechanism.
