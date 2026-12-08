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
  and `hold`: velocity mode with `input_vel 0` (ramped), then hold. Limits
  are checked on the ESP32 before a command is sent.
- **Fault mapping:** a heartbeat with a non-zero axis error, or no heartbeat
  for 500 ms while enabled → a new fault code **`DRIVER`** ("the motor driver
  reports an error or stopped answering"), disable and latch. `DRIVER` is an
  additive code in DEVICE_PROTOCOL §6; it latches like the others (SAFETY.md
  rule 4, unchanged).
- **Node IDs** come from the channel's `motor` settings in the hardware
  profile (`motor: {type: odrive_can, node_id: 2}`).
- `CAPABILITIES`: `motor: ["odrive_can"]`, `encoder: ["odrive"]`,
  `control: ["position","velocity"]`, `telemetry: ["pos","vel","err","cur"]`,
  `gains: ["pos_gain","vel_gain","vel_integrator_gain"]`.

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
