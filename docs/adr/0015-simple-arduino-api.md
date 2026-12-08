# ADR-0015: A simple Arduino API on top of RoboSimDevice

- **Status:** Accepted by delegation (owner, 2026-12-08); the owner may overrule
- **Date:** 2026-12-08
- **Deciders:** window 1 (coordinator), by the owner's delegation for Phases 5–6

## Context
The owner's DCLabRobot library (`legacy/v6/firmware/DCLabRobot/`) lets a
beginner write a working sketch in a few lines
(`robot.begin(); robot.addJoint("base", motor); robot.update();`). Using
`RoboSimDevice` today means wiring `Device`, transports, `Channel`s, motors
and encoders by hand (HARDWARE_ABSTRACTION §6). The owner wants the same
simplicity on top of our library, in Phase 5, next to the ODrive CAN driver
([ADR-0014](0014-odrive-can-channel.md)).

DCLabRobot also puts gear ratios and joint limits in the sketch. In this
platform they live in the robot file and the mapping and reach the device in
`CONFIGURE_JOINT` (SAFETY.md rule 2).

## Options considered
1. **Copy DCLabRobot's API as it is**, gear ratio and limits included.
   - Pro: familiar to the owner.
   - Con: two places for the gear ratio and the limits (sketch and robot
     file), which can disagree: a double gear ratio or a looser limit.
2. **A thin builder over `RoboSimDevice`**: one header `RoboSim.h`, a global
   `robot`, `robot.addJoint(name, driver[, encoder])` with drivers that wrap
   the existing channels (`ODrive(can, nodeId)`, `StepDir(step, dir, en)`,
   `PwmHBridge(pwm, dir)`) and encoders (`Quadrature(a, b, cpr)`), CAN back
   ends `CanBus::twai(tx, rx, bitrate)` / `CanBus::mcp2515(cs, bitrate,
   crystalHz)`, and `robot.begin(Serial, baud)` or `robot.beginWiFi(ssid,
   password)`, then `robot.update()` in `loop()`. Gear ratio and limits stay
   on the host; the driver can pass a `gear_ratio` hint in its channel's
   `CAPABILITIES` `settings`, which the connect wizard pre-fills.
   - Pro: the 3-line sketch, the same protocol, safety and tests as every
     other port; one place for gear ratio and limits.
   - Con: differs from DCLabRobot on gear ratio and limits (documented, with
     a "from DCLabRobot" table).
3. **No new API; better examples only.**
   - Pro: nothing to maintain.
   - Con: not what the owner asked for.

## Decision
Option 2. Names follow DCLabRobot where the meaning is the same
(`addJoint`, `update`, `CanBus::mcp2515`). The builder allocates from
fixed-size pools sized by `config.h` (no heap after `setup()`), so it also
fits the smaller boards. Wi-Fi credentials are passed by the sketch (never
committed; the examples include `wifi_secrets.h`, git-ignored, as in P4-T4).

## Consequences
- An `Arduino IDE`-installable library: `library.properties` and `examples/`.
- The owner's bench sketch is ~6 lines (example `01_ODriveCAN`).
- Phase 6's hardware setup page can generate a sketch with this API.
- Follow-up: P5-T12.

## Revisit if
Users need per-joint settings on the device that the host can't send
(e.g. pin-level options that change at run time).
