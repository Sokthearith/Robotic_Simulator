# 🔌 The owner's bench: ESP32 → CAN → MKS ODrive Mini

> Status: 🟡 **driver built and tested in simulation, bench tests pending.**
> The `esp32_odrive` firmware (P5-T11, [ADR-0014](../adr/0014-odrive-can-channel.md))
> drives one ODrive over CAN with either back end. It builds in CI and passes
> the whole device conformance suite against a simulated ODrive on a
> simulated CAN bus (`native_device --odrive 2`). Nobody has flashed it on
> the bench yet: that is HT-10 to HT-15 ([HARDWARE_TESTS.md](../HARDWARE_TESTS.md)).

This page describes the project owner's real hardware (owner, 2026-12-08). It
replaces the "custom closed-loop stepper PCB" that the Phase 3 docs guessed
at. The stepper path stays in the library as a generic option for other
boards.

## What's on the bench

Everything in this table comes from the owner (2026-12-08) and from the
owner's v6 prototype and its `DCLabRobot` Arduino library
([`legacy/v6/`](../../legacy/v6/README.md), reference only).

```mermaid
flowchart LR
    PC["Laptop<br/>(the app)"] -->|"USB-C<br/>protocol v0"| ESP["FireBeetle 2 ESP32-E"]
    ESP -->|"SPI"| MCP["MCP2515 module<br/>(option A)"]
    ESP -->|"TWAI TX/RX"| XCVR["CAN transceiver<br/>(option B)"]
    MCP -->|"CANH / CANL<br/>250 kbit/s"| OD["MKS ODrive Mini<br/>node ID 2"]
    XCVR -->|"CANH / CANL"| OD
    OD --> M["Motor + 1:100 gearbox"]
```

| Part | What it is | Facts |
|---|---|---|
| Microcontroller | DFRobot **FireBeetle 2 ESP32-E** | USB-C to the laptop; the same ESP32 family as the `esp32_placeholder` build |
| CAN, option A | **MCP2515 SPI module** (the blue MCP2515 + TJA1050 board) | CS **GPIO 5**, SCK **18**, MISO (SO) **19**, MOSI (SI) **23**, INT not used; **8 MHz** crystal; **250 kbit/s** |
| CAN, option B | The ESP32's built-in CAN (**TWAI**) with a **TJA1050** or **MCP2562** transceiver | TX **GPIO 5**, RX **GPIO 4**, as DCLabRobot's example (`CanBus can(5, 4, …)`). Options A and B are either/or: both use GPIO 5 |
| Motor driver | **MKS ODrive Mini**, one per joint | ODrive firmware **0.5.x**, the **CANSimple** protocol; one motor per board (axis0); **node ID 2** |
| Gearbox | **1:100** | The joint angle is the motor angle ÷ 100 |

## Which firmware to flash

| Your CAN hardware | PlatformIO env | Flash it (the owner does; agents never flash) |
|---|---|---|
| ESP32's own CAN (TWAI) + TJA1050 / MCP2562 | `esp32_odrive` (the default) | `pio run -e esp32_odrive -d firmware -t upload` |
| MCP2515 SPI module | `esp32_odrive_mcp2515` | `pio run -e esp32_odrive_mcp2515 -d firmware -t upload` |

Both builds are the same app ([`firmware/src/esp32_odrive/`](../../firmware/src/esp32_odrive/main.cpp))
with a different CAN back end. Pins, bit rate, crystal and node id live in
[`board_config.h`](../../firmware/src/esp32_odrive/board_config.h): values
from the owner are marked `OWNER BENCH`, guesses `PLACEHOLDER (NEEDS_HUMAN)`
(the E-stop pin, the ODrive gains the firmware starts from, the
following-error limit). The host side is
[`profiles/esp32_odrive_can.example.yaml`](../../profiles/esp32_odrive_can.example.yaml).

| Build | RAM | Flash |
|---|---|---|
| `esp32_odrive` (TWAI) | 19.9 % (65 320 B) | 26.5 % (347 577 B) |
| `esp32_odrive_mcp2515` | 20.0 % (65 440 B) | 26.4 % (346 529 B) |

## Wiring

### Option A: MCP2515 module

| MCP2515 module | FireBeetle 2 ESP32-E | Note |
|---|---|---|
| VCC | 5 V (VCC/USB pin) | most modules need 5 V for their TJA1050 |
| GND | GND | |
| CS | GPIO 5 | |
| SCK | GPIO 18 | |
| SI (MOSI) | GPIO 23 | 3.3 V out of the ESP32 is a valid high for the MCP2515 |
| SO (MISO) | GPIO 19 **through a divider** | 5 V → 3.3 V: SO → 1 kΩ → GPIO 19, GPIO 19 → 2 kΩ → GND |
| INT | not connected | the firmware polls every millisecond |
| CANH / CANL | to the ODrive's CANH / CANL | |

- **The MISO divider is not optional.** The module's SO line swings to 5 V;
  the ESP32's inputs are 3.3 V parts. 1 kΩ in series and 2 kΩ to ground gives
  3.3 V.
- **Crystal.** Read the can on the module: `8.000` is 8 MHz (the owner's),
  `16.000` is 16 MHz. Set `kMcpCrystalHz` to match; a wrong value gives a
  wrong bit rate and nothing is received (the channel then reports `DRIVER`:
  no heartbeat).
- The MCP2515 has two receive buffers. The firmware reads them every 1 ms,
  and staggers its requests so replies don't bunch up; a lost frame is
  counted (`Mcp2515CanBus::stats().rx_overruns`) and the next one 10 ms later
  replaces it.

### Option B: TWAI + transceiver

| Transceiver | FireBeetle 2 ESP32-E | Note |
|---|---|---|
| TXD (CTX) | GPIO 5 | |
| RXD (CRX) | GPIO 4 | a TJA1050 drives 5 V here: use the same 1 kΩ / 2 kΩ divider |
| VCC | 5 V (TJA1050) or 3.3 V / VIO (MCP2562, SN65HVD230) | |
| GND | GND | |
| CANH / CANL | to the ODrive's CANH / CANL | |

A 3.3 V transceiver (SN65HVD230, TJA1051T/3) or an MCP2562 with its VIO pin
at 3.3 V needs no divider.

### Both options

- **Termination.** 120 Ω only at the two ends of the bus. The MKS ODrive Mini
  and many modules have a jumper or a fitted resistor: count them.
- **Ground.** A common ground between the ESP32 side and every ODrive.
- **E-stop.** The firmware reads an E-stop input (`kEstopPin`, a normally
  closed contact to GND, fail-safe: nothing wired = E-stop active, so the
  device refuses `ENABLE`). The E-stop must also cut the ODrive's DC supply in
  hardware ([SAFETY.md](../SAFETY.md)).

## Set up the ODrive (odrivetool)

The ODrive keeps its own settings; the firmware doesn't push any at boot. Set
these once with `odrivetool` over USB, then `odrv0.save_configuration()`.
Names are ODrive 0.5.x; 0.5.1 spells some of them `can_node_id` and
`can_heartbeat_rate_ms` instead of `can.node_id` and `can.heartbeat_rate_ms`.

| Setting | Value | Why |
|---|---|---|
| `odrv0.can.config.baud_rate` | `250000` | = `kCanBitrate` |
| `odrv0.axis0.config.can.node_id` | `2` | = `kNodeId` and the profile's `node_id` |
| `odrv0.axis1.config.can.node_id` | a free id, e.g. `63` | the unused axis1 would collide otherwise |
| `odrv0.axis0.config.can.heartbeat_rate_ms` | `100` (the default) | the firmware latches `DRIVER` after 500 ms without one |
| `odrv0.axis0.motor.config.current_lim` | your motor's, **no looser than the robot file allows** | the ODrive's own layer under the firmware's limits |
| `odrv0.axis0.controller.config.vel_limit` | turns/s at the motor, **no looser than** the joint's `vel` × 100 / 2π (+ a margin) | the same |
| `odrv0.axis0.trap_traj.config.*` | no looser than the joint's limits × 100 | unused by the firmware (it streams its own trajectory), but a safe floor |
| `odrv0.axis0.controller.config.pos_gain`, `vel_gain`, `vel_integrator_gain` | your tuning | copy them into `board_config.h` (`kPosGain`, …): the firmware reports and changes the ODrive's gains, and a `SET_GAINS` that names one of them sends the others from there |
| `odrv0.axis0.config.watchdog_timeout` = `0.2`, `enable_watchdog` = `True` | recommended | if the ESP32 dies mid-move (the FireBeetle is powered by the USB cable), the ODrive would keep the last setpoint. In 0.5.x every CANSimple message to the axis feeds this watchdog, and the firmware sends one every 10 ms while enabled. **Check it in HT-11** (pull the USB cable while the motor turns). Set `enable_watchdog` *after* the axis is in IDLE, or it trips at once |

## How the firmware drives the ODrive

[`ODriveChannel`](../../firmware/lib/RoboSimDevice/src/odrive/ODriveChannel.h)
is an `IChannel` like the stepper channel, so protocol v0, the host and the
app don't change. The ODrive runs the motor's loops; the ESP32 keeps the
limits, the trajectory, the watchdog, the faults and STOP
([HARDWARE_ABSTRACTION.md §6](../HARDWARE_ABSTRACTION.md#interfaces)).

| What | How on the CAN bus (CANSimple 0.5, id = node × 32 + cmd) | Rate |
|---|---|---|
| Enable | `Set_Input_Vel 0`, `Set_Controller_Mode`, `Set_Input_Pos here`, then `Set_Axis_State CLOSED_LOOP_CONTROL` | once |
| A move | `Set_Input_Vel`: the trajectory's speed over the next 10 ms plus a small position correction (velocity mode) | every 10 ms |
| At rest | `Set_Input_Pos`: the position to hold (position mode) | every 10 ms |
| STOP `disable`, a fault (but `LIMIT`) | `Set_Axis_State IDLE` | the same 1 ms tick |
| Feedback | `Get_Encoder_Estimates` (RTR) → position and velocity | every 10 ms |
| | `Get_Iq` (RTR) → current (telemetry `cur`) | every 100 ms |
| | Heartbeat from the ODrive: axis state and error | every 100 ms |
| `CLEAR_FAULT` | `Clear_Errors` | once |
| `SET_GAINS` | one `Set_Pos_Gain` + one `Set_Vel_Gains` | once |

**Bus load.** Measured in the simulation at 250 kbit/s with two axes, setpoints
at 100 Hz and telemetry at 100 Hz: **28.6 %** (200 setpoints, 220 requests,
220 replies, 20 heartbeats a second). One axis is about half that.

**Faults.** The channel latches `DRIVER` (and puts the axis in IDLE) when a
heartbeat carries an axis error, when no heartbeat or estimate came for
500 ms while enabled, when the axis didn't reach closed loop 500 ms after
`ENABLE`, or when the bus is off. `FOLLOWING_ERROR` when the motor is more
than `kFollowingErrorRad` (motor shaft) behind the trajectory. `LIMIT`
ramps down and holds, like every channel. `CLEAR_FAULT` also clears the
ODrive's errors.

**Node id.** The firmware drives the node id compiled into `board_config.h`.
If the profile's `motor.node_id` is another one, `CONFIGURE_JOINT` is refused
when the app connects, with both ids in the message, e.g.
`channel 0: profile node_id 3, but this firmware drives node 2`. A profile
without `node_id` uses the firmware's.

## Try it without the bench

The PC build runs the same channel code against simulated ODrives:

```bash
pio run -e native_device -d firmware
firmware/.pio/build/native_device/program --pty --odrive 1     # one ODrive channel, node 2
robotic-simulator conformance --spawn "firmware/.pio/build/native_device/program --odrive 2" --level motion --allow-motion
```

`stall 0` on its stdin blocks the simulated motor (→ `FOLLOWING_ERROR`), as
for the stepper channels.

## Known gaps

- Not run on the bench yet (HT-10 to HT-15).
- The simulated ODrive is tuned stiffer than the ODrive's defaults (`pos_gain`
  40 instead of 20) so a stop settles inside the conformance suite's windows.
  With the default 20 a decelerated stop takes about 0.1 s longer to settle
  to under 1 mrad/s; on the bench, tune the gains (HT-13, HT-14).
- The ODrive's own watchdog is recommended above but not configured by the
  firmware (CANSimple 0.5 can't set it).
- One ODrive (axis0) per board; axis1 of a two-axis ODrive is not driven.

## Bench tests

The owner runs these by hand; agents never flash a board or move a motor.
They are listed in [HARDWARE_TESTS.md](../HARDWARE_TESTS.md): **HT-10 to
HT-15**.
