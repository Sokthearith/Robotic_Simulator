# ADR-0014: ODrive over CAN as a channel of the ESP32 device

- **Status:** Accepted by delegation (owner, 2026-12-08); the owner may overrule
- **Date:** 2026-12-08
- **Deciders:** window 1 (coordinator), by the owner's delegation for Phases 5–6

## Context
The owner's real bench (2026-12-08, `legacy/v6/`, DCLabRobot 0.2.0): laptop
USB-C → ESP32 (FireBeetle 2 ESP32-E) → CAN, either through an **MCP2515** SPI
module (CS 5, SPI 18/19/23, 250 kbit/s, 8 MHz crystal) or a **TJA1050 /
MCP2562** transceiver on the ESP32's TWAI pins → **MKS ODrive Mini** boards
(ODrive firmware 0.5.x, CANSimple, one motor per board, node ID 2, 1:100
gearbox). It replaces the "custom closed-loop stepper PCB" assumed in
Phase 3.

The ODrive runs its own position/velocity/current loops at 8 kHz. Our device
contract ([HARDWARE_ABSTRACTION.md](../HARDWARE_ABSTRACTION.md) §6) is: the
`RoboSimDevice` library speaks protocol v0, and each channel enforces limits,
the watchdog, faults and safe stop
([ADR-0006](0006-real-time-control-on-microcontroller.md)).

## Options considered
1. **The backend talks CAN** (a USB-CAN adapter, python-can).
   - Pro: no ESP32 code.
   - Con: puts the device boundary in the backend, outside protocol v0; no
     watchdog on a microcontroller; the owner's bench has no USB-CAN
     adapter.
2. **The ESP32 runs our PID; the ODrive is a torque/current amplifier.**
   - Pro: the same `PidChannel` as the other ports.
   - Con: a 1 kHz loop over 250 kbit/s CAN (feedback + command frames per
     axis) is near the bus limit and adds latency; throws away the ODrive's
     tuned 8 kHz loop.
3. **An `ODriveChannel`: a `Channel` whose loop runs on the ODrive.** The
   ESP32 keeps the protocol, limits, watchdog, faults and STOP; it sends
   CANSimple position (trapezoidal trajectory) or velocity commands, reads
   `Heartbeat` and `Get_Encoder_Estimates`, and maps its gains
   (`pos_gain`, `vel_gain`, `vel_integrator_gain`, [ADR-0011](0011-live-gain-tuning.md))
   to `Set_Pos_Gain`/`Set_Vel_Gains`. Two CAN back ends behind one
   `ICanBus` interface: `TwaiCanBus` (ESP32 TWAI + transceiver) and
   `Mcp2515CanBus` (MCP2515 over SPI, via the `autowp-mcp2515` library
   pinned in `platformio.ini`). A `SimCanBus` + `SimODrive` pair lets the
   native tests and `native_device` run it all without hardware.
   - Pro: keeps the protocol, the backend and the UI unchanged (an ODrive
     joint is just a channel with its capabilities); uses the ODrive's loop;
     modest CAN load (commands at the setpoint rate, feedback at the
     telemetry rate); fully testable on a PC.
   - Con: the channel's "PID" is the ODrive's cascade, so its gains differ
     (handled by ADR-0011); the ODrive has its own limits, which must not be
     looser than ours (set with odrivetool, a bench step).

## Decision
Option 3. Details:
- **Units:** the channel reports the **motor** shaft in rad (the ODrive's
  turns × 2π). The 1:100 gearbox is the backend mapping's `gear_ratio: 100`,
  like any other joint.
- **Watchdog, STOP `disable`, faults:** `Set_Axis_State IDLE`. STOP `decel`
  and `hold`: velocity mode with `input_vel 0` (ramped), then hold.
  *(Amended: D1 and D2 below.)* Limits
  are checked on the ESP32 before a command is sent.
- **Fault mapping:** a heartbeat with a non-zero axis error, or no heartbeat
  for 500 ms while enabled → a new fault code **`DRIVER`** ("the motor driver
  reports an error or stopped answering"), disable and latch. `DRIVER` is an
  additive code in DEVICE_PROTOCOL §6; it latches like the others (SAFETY.md
  rule 4, unchanged).
- **Node IDs** come from the channel's `motor` settings in the hardware
  profile (`motor: {type: odrive_can, node_id: 2}`). *(Amended below: the
  firmware's id is compiled in and the profile's is checked against it.)*
- `CAPABILITIES`: `motor: ["odrive_can"]`, `encoder: ["odrive"]`,
  `control: ["position","velocity"]`, `telemetry: ["pos","vel","err","cur"]`,
  `gains: ["pos_gain","vel_gain","vel_integrator_gain"]`.

## Amendments 2026-12-08

Decided by the coordinator (by the owner's delegation) in the review of
P5-T11 (PR #94). They replace the Decision's text where they differ.

- **D1. The watchdog follows `stop_mode`.** The firmware watchdog (no host
  heartbeat) does the joint's configured `stop_mode`, as on every channel
  (DEVICE_PROTOCOL.md §6): `decel` ramps down and holds in closed loop,
  `disable` puts the axis IDLE. STOP `disable` and every fault but `LIMIT`
  still put it IDLE at once.
- **D2. Position streaming, never a mode switch.** The ODrive runs
  `POSITION_CONTROL` with `PASSTHROUGH` input from `ENABLE` on. The channel
  sends `Set_Input_Pos` with `vel_ff` (`torque_ff` 0), taken from its own
  trajectory, every 5 ms while moving and every 10 ms at rest. `ENABLE`
  sends `Set_Input_Vel 0`, `Set_Input_Pos` (here), `Set_Controller_Mode`,
  `Set_Limits` (0x0F: the joint's `vel` × 1.25 and the board's current
  limit), then `CLOSED_LOOP_CONTROL`, each queued only after the one before
  it, so the drive never runs a position loop on a stale input position. A
  stream that stops leaves the drive holding a position, never running at an
  old speed (this replaces "STOP `decel`: velocity mode with `input_vel 0`").
  The ODrive's own watchdog (`enable_watchdog`, `watchdog_timeout` 0.2 s) and
  `startup_closed_loop_control = False` are REQUIRED settings, checked in
  HT-10 and HT-11. Back ends keep frame order (the MCP2515 back end through
  an ordered software queue).
- **D3. Gains are not pushed at boot.** The drive keeps its saved gains. A
  `SET_GAINS` never sends a value the drive wasn't given: unless the board
  says its compiled-in gains match the drive, `vel_gain` and
  `vel_integrator_gain` (one frame) must be named together the first time.
- **D4. The simulated ODrive uses `pos_gain` 40** (the ODrive default is 20),
  so a decelerated stop settles within the conformance suite's windows.
  HT-11 notes that a real drive at its default gains may miss them.
- **Node ids** are compiled into the firmware (`board_config.h`). A profile
  `motor.node_id` that differs is refused at connect (`CONFIGURE_JOINT`),
  naming both ids; one that isn't an integer is refused too; none uses the
  firmware's.
- **A restarted ODrive** (a heartbeat after more than 500 ms of silence, or
  an axis error that cleared without `Clear_Errors`) latches `DRIVER` and
  clears `homed` and the `SET_ZERO` offset: its encoder count started over.
- **Round 2 of the review (SAFETY.md rule 1 and §3).** `ENABLE` needs a live
  drive: a heartbeat within 500 ms and no axis error, else `NACK DRIVER`
  and `DRIVER` latched (all or nothing, through the new
  `IChannel::checkEnable()`). Whenever the axis is disabled the channel
  first drops its frames still queued (the new `ICanBus::dropPending()`,
  which also aborts the controller's own frame), then queues IDLE: with no
  node to acknowledge, a held `CLOSED_LOOP` would otherwise reach the drive
  at power-up. Both back ends keep an ordered software queue for this. The
  current limit `Set_Limits` writes is the board's `kCurrentLimitA`, which
  ships as 0 ("not set"): `ENABLE` is refused (`NACK CONFIG`) until the
  owner sets it to odrivetool's value or lower, like the E-stop pin.
- **Round 3.** Aborting a queued frame never blocks the control tick: the
  MCP2515 back end clears TXB0's transmit request with one SPI write (no
  chip reset), TWAI stops and restarts its controller. IDLE then goes to the
  head of the software queue (`ICanBus::sendFirst`). An axis error still
  there two heartbeats after `Clear_Errors` is reported as `DRIVER` on
  `ENABLE`.

## Consequences
- The ESP32 port gains a CAN layer, the first board-specific driver that
  owns its own loop. The other ports are unaffected.
- The owner must set the ODrive's own current, velocity and trajectory
  limits with odrivetool, no looser than the robot file's (a bench check,
  HT-10).
- Follow-up: P5-T10 (CANSimple codec, SimCanBus, SimODrive), P5-T11
  (ODriveChannel, both back ends, the ESP32 env, `native_device --odrive`).
  A simple Arduino-style API on top of this is
  [ADR-0015](0015-simple-arduino-api.md) (P5-T12).

## Revisit if
ODrive firmware 0.6 (a different CAN protocol) is used, or a CAN board needs
the ESP32 to close the loop.
