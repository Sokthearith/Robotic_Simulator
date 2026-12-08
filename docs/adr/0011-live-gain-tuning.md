# ADR-0011: Live controller gain tuning (`SET_GAINS`)

- **Status:** Accepted by delegation (owner, 2026-12-08); the owner may overrule
- **Date:** 2026-12-08
- **Deciders:** window 1 (coordinator), by the owner's delegation for Phases 5–6

## Context
Phase 5 adds a PID panel ([PROJECT_SPEC.md](../PROJECT_SPEC.md) §8). The
loop runs on the device ([ADR-0006](0006-real-time-control-on-microcontroller.md)),
so tuning means sending new gains to it. Today:

- `CONFIGURE_JOINT` already carries `pid?: {kp, ki, kd, i_max}`, but the
  device answers `NACK CONFIG` while the channel is enabled
  ([DEVICE_PROTOCOL.md](../DEVICE_PROTOCOL.md) §6). Tuning is done with the
  motor running: change a gain, run a step, look, repeat.
- `CAPABILITIES.features` already reserves `pid_tuning`, with no message
  behind it.
- The owner's real drive, an MKS ODrive Mini (ODrive 0.5.x, CANSimple), runs
  a cascaded loop with **different gains**: `pos_gain`, `vel_gain`,
  `vel_integrator_gain` (CANSimple `Set_Pos_Gain` 0x1A, `Set_Vel_Gains`
  0x1B). A fixed `{kp, ki, kd}` doesn't describe it.

## Options considered
1. **No protocol change: disable, `CONFIGURE_JOINT`, enable** for every gain
   change.
   - Pro: nothing new on the wire.
   - Con: every change drops the motor (a loaded joint sags), resets the
     speed cap to 25 % (SAFETY.md rule 9) and needs a new `hw.enable`. Tuning
     becomes slow and confusing. Still assumes `{kp, ki, kd}`.
2. **A new v0 message `SET_GAINS {ch, gains: {name: value, …}}`**, accepted
   while enabled, offered only when `features` lists `pid_tuning`. Each
   channel lists the gain names it takes in `CAPABILITIES`
   (`gains: ["kp","ki","kd","i_max"]`, or
   `["pos_gain","vel_gain","vel_integrator_gain"]` for an ODrive channel).
   - Pro: change gains with the motor running. One message for every kind of
     controller; the UI builds its fields from the names (capability-driven,
     no board types in the frontend). Additive: a device without
     `pid_tuning` is unchanged.
   - Con: a protocol addition (new type, new capability field), so FakeDevice,
     the Python codec, the firmware and the vectors all change.
3. **Allow `CONFIGURE_JOINT` while enabled.**
   - Pro: no new message type.
   - Con: `CONFIGURE_JOINT` also changes limits, motor and encoder settings,
     which must not change under a running motor. Splitting "which fields are
     allowed when" makes the rules harder to read and test.

## Decision
Option 2. `SET_GAINS {ch, gains}` is a host→device message, answered `ACK` or
`NACK`. Rules:
- Only on a device whose `features` lists `pid_tuning` (else the backend
  answers `NOT_SUPPORTED` and sends nothing; a device that gets it anyway
  answers `NACK UNKNOWN_TYPE`).
- Every name must be in that channel's `gains` list, and every value finite
  and ≥ 0 (else `NACK INVALID`). Names not sent keep their value.
- Allowed enabled or disabled. It never moves the target, resets the
  trajectory or clears a fault. The controller keeps its integrator, clamped
  to the new `i_max`.
- Idempotent, so retried like the other `SET_*` (§5).
- `CONFIGURE_JOINT`'s `pid` stays as the gains used at enable time.

## Consequences
- The PID panel is generic: it shows the fields the channel names.
- Bad gains can make a joint oscillate. The device's existing protections
  still apply and are unchanged: following error disables and latches
  (SAFETY.md rule 6), limits (rule 2), the watchdog (rule 3), STOP (rule 10).
  No SAFETY.md rule changes. As a guard against typos, the backend asks
  for confirmation (`CONFIRM_NEEDED`) before a gain grows more than 10×.
- Follow-up: P5-T1 (docs, Python codec, contract), P5-T4 (FakeDevice),
  P5-T9 (firmware), P5-T11 (the ODrive channel maps its gains to 0x1A/0x1B).

## Revisit if
A controller needs gains that aren't plain numbers (tables, filters), or
gain changes must be atomic across channels.
