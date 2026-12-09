# ADR-0029: Bench motions: calibration moves, automatic tuning and test patterns on real motors

- **Status:** Accepted (owner, 2026-12-08): a SAFETY.md rule change approved by the owner
- **Date:** 2026-12-08
- **Deciders:** project owner

## Context
v7.4's calibration wizard makes short **open-loop** moves to find reversed
motors and encoders, a ±15° back-and-forth to measure the gear ratio, and
**automatic tuning** (step tests that raise or lower the gains by
themselves). Its motor lab plays test patterns. These touch SAFETY.md
rules 1, 2, 6 and 9: an open-loop move has no following error and no
position limit on the device, and automatic tuning changes gains without
a person choosing each value.

## Decision (owner, 2026-12-08)
Allowed **with limits**:
1. Only after the user confirms, in the app, that the motors are on the
   **bench** (off the mechanism, or the joint free to turn) and the
   **E-stop is in reach**. The confirmation (`hw.bench.confirm`) lasts for
   the session and is asked again after a reconnect, a fault or a new robot.
2. Every such move is **≤ 15°** (or 15 mm) from where it starts and runs at
   **≤ 25 %** of the joint's velocity limit.
3. **Open-loop direction test**: a new device message `TEST_MOVE {ch,
   travel, duty, timeout_ms}`, bounded **on the device** (travel ≤ the
   `test_move_max` sent in `CONFIGURE_JOINT`, duty ≤ 0.3, time ≤ 2 s),
   stopped by `STOP`, `ESTOP` and the watchdog, answered with the encoder
   counts it saw. Only MCU-driven motors (the ODrive checks its own motor;
   its joints use a 5° closed-loop jog).
4. **Automatic tuning** runs step tests (ADR-0013, ≤ 6 runs) and **stops on
   overshoot** above the target (10 % by default); it **never sets a gain
   above 10× its starting value without asking** (ADR-0011's
   `CONFIRM_NEEDED` guard); on a fault or STOP it restores the starting
   gains; the user keeps or discards the result.
5. **Lab test patterns** (back-and-forth, sine, triangle on one joint) are
   generated in the backend and fall under the same rules: bench confirmed,
   amplitude ≤ 15°, speed ≤ 25 %, path checked for collisions up front,
   stopped by STOP, a fault, disconnect or closing the tab.
   *(Confirmed by the owner on 2026-12-09, after area G was built: "Keep
   bench rules". Patterns are bench motions, not programs; former ROADMAP
   open decision #28.)*

SAFETY.md gains this as **rule 11**, written by the calibration task (P7-T25).

## Consequences
- The calibration wizard and auto-tune work on real motors, inside a bench-only envelope.
- Device protocol: `TEST_MOVE` and `TEST_MOVE_DONE`, `test_move_max` in
  `CONFIGURE_JOINT`, `features: test_move` (additive).
- Bench tests HT-36…HT-38 check the limits on the owner's bench.

## Revisit if
A user needs calibration with the mechanism attached (then a separate, stricter envelope).
