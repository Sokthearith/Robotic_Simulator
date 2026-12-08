# 🔌 The owner's bench: ESP32 → CAN → MKS ODrive Mini

> Status: 📋 **driver planned for Phase 5.** This page describes the project
> owner's real hardware (owner, 2026-12-08). The RoboSimDevice firmware does
> **not** drive an ODrive yet: that is P5-T10 (CAN codec and a simulated
> ODrive) and P5-T11 (the ODrive channel on the ESP32), decided in
> [ADR-0014](../adr/0014-odrive-can-channel.md). Today's
> `esp32_placeholder` build still uses invented step/dir pins (see
> [HARDWARE_TESTS.md](../HARDWARE_TESTS.md)).

It replaces the "custom closed-loop stepper PCB" that the Phase 3 docs
guessed at. The stepper path stays in the library as a generic option for
other boards.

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
| CAN, option B | The ESP32's built-in CAN (**TWAI**) with a **TJA1050** or **MCP2562** transceiver | DCLabRobot's example uses TX **GPIO 5**, RX **GPIO 4** (`CanBus can(5, 4, …)`). Options A and B are either/or: both use GPIO 5 |
| Motor driver | **MKS ODrive Mini**, one per joint | ODrive firmware **0.5.x**, the **CANSimple** protocol; one motor per board (axis0); **node ID 2** |
| Gearbox | **1:100** | The joint angle is the motor angle ÷ 100 |

## Wiring notes (from the DCLabRobot README)

- **Levels.** Most MCP2515 modules run at 5 V, so their MISO line is 5 V and
  the ESP32 is a 3.3 V part. Put a 1 kΩ / 2 kΩ divider on MISO. The TJA1050 is
  also a 5 V transceiver: its RX output needs the same care. A 3.3 V
  transceiver (SN65HVD230, TJA1051T/3) or an MCP2562 with its VIO pin at 3.3 V
  avoids this.
- **Crystal.** The third number of `CanBus::mcp2515(5, 250000, 8000000)` is
  the crystal printed on the module (8.000 = 8 MHz). A wrong value makes the
  bit rate wrong, and nothing is received.
- **Bus.** 120 Ω termination only at the two ends of the bus. Common ground
  between the ESP32 side and every ODrive.
- **Node IDs.** Each axis needs a unique CAN node ID. The MKS ODrive Mini uses
  axis0; park its unused axis1 on another free ID on every board, or it
  collides with the others.
- **Firmware.** Keep ODrive firmware 0.5.x on the MKS boards: CANSimple
  changed in later versions.
- **Limits on the ODrive.** Set its own current, velocity and trajectory
  limits with odrivetool, no looser than the robot file. They stay a layer
  under the firmware's limits.

## How it fits the platform (Phase 5)

[ADR-0014](../adr/0014-odrive-can-channel.md) has the details. In short:

- The ODrive runs its own position loop. The ESP32 keeps protocol v0, the
  limits, the watchdog, faults and STOP, like every other board
  ([SAFETY.md](../SAFETY.md)).
- One CAN interface in the library, with two back ends: TWAI and MCP2515.
- A **simulated ODrive** on a simulated CAN bus, so the driver is tested in
  CI without any hardware.
- The gear ratio and the joint limits stay in the hardware profile and the
  robot file, on the host (as for every board).

## Bench tests

The owner runs these by hand; agents never flash a board or move a motor.
They are listed in [HARDWARE_TESTS.md](../HARDWARE_TESTS.md): **HT-10 to
HT-15**, available once P5-T11 is merged.
