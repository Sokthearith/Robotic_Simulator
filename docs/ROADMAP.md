# 🗺️ Roadmap

**Legend:** ✅ implemented · 🟡 partial · 🚧 in progress · 📋 planned · 🔮 future

_Last updated: 2026-12-07_

```mermaid
flowchart LR
    P1["1 · Visualization<br/>🟡 v4 prototype"] --> P15["1.5 · Foundation<br/>✅ done"]
    P15 --> P2["2 · Local hardware comms<br/>✅ done"]
    P2 --> P3["3 · ESP32 + custom PCB<br/>🟡 done in simulation"]
    P3 --> P4["4 · Universal hardware<br/>🚧 in progress"]
    P4 --> P5["5 · Control & analysis<br/>📋"]
    P5 --> P6["6 · CAD · URDF · ROS 2<br/>🔮"]
    style P4 fill:#4F46E5,color:#fff
```

---

## Phase 1: Visualization · 🟡 mostly done in the v4 prototype

| Item | Status |
|---|---|
| 3D visualizer, dark and light themes | ✅ Vite + TypeScript port of v4 (Phase 1.5 Step 1) |
| Robot movement and animation (circle, box, Lissajous paths) | ✅ v4; now from each robot file's `display.paths` (Phase 1.5) |
| Forward kinematics | ✅ generic, from the robot file (Phase 1.5) |
| Inverse kinematics (DLS for 6-DOF, analytical SCARA) | ✅ generic DLS + SCARA plugin (Phase 1.5) |
| Manual joint control | ✅ v4 |
| Interference checking | ✅ backend check (`collision/`, Phase 2) + browser highlight |
| Reusable robot description | ✅ one file feeds the viewer, FK, IK, collision options and demo paths (Phase 1.5) |

## Phase 1.5: Foundation · ✅ done ([detailed plan](PLAN-phase-1.5.md))

Make what v4 does **generic**, so any robot comes from a file, before any
hardware work starts.

| Step | Item | Status |
|---|---|---|
| 1 | Repo layout, FastAPI backend package, Vite + TS frontend port, regression tests | ✅ |
| 2 | Robot description format + the two v4 robots converted (Z-up) | ✅ |
| 3 | Generic FK (Python) + generic mesh builder (TS) | ✅ |
| 4 | Generic IK (DLS + SCARA plugin) | ✅ |
| 5 | Joint-state source, sessions, WebSocket state stream | ✅ |
| ✔ | **Done when:** a 3rd robot works by adding only a YAML file | ✅ `robots/planar_3dof.yaml` (and `two_link_arm.yaml`) |

## Phase 2: Local hardware communication · ✅ done ([detailed plan](PLAN-phase-2.md))

| Item | Status |
|---|---|
| WebSocket hardware messages ([API](WEBSOCKET_API.md#5-hardware--phase-2-motion--phase-3)) | ✅ `hw.*` (P2-T6); motion (`hw.enable`, `hw.jog`, …) added in Phase 3 (P3-T8) |
| Serial port discovery and connect/disconnect | ✅ backend: `discovery.py`, serial / pty / loopback transports, `DeviceManager` (P2-T2, P2-T5) |
| Device protocol v0 codec + `HELLO` / `GET_CAPABILITIES` handshake | ✅ codec (P2-T1), multi-line `CAPABILITIES` ([ADR-0009](adr/0009-capabilities-across-lines.md)), `DeviceClient` (P2-T4) |
| **FakeDevice** (protocol-complete simulator) for testing without hardware | ✅ in-process and on a pseudo-terminal (`--pty`) (P2-T3) |
| Connect wizard UI, status bar, STOP button, fault banner | ✅ wizard (P2-T8), hardware shell and the Playwright "Done when" test, in-process and on a pseudo-terminal (P2-T9) |
| Collision check moved to the backend | ✅ `collision/`, sent as `state.collision` (P2-T7); hardware targets that collide are refused (P3-T8) |

## Phase 3: Embedded integration · 🟡 done in simulation, hardware test pending ([detailed plan](PLAN-phase-3.md))

| Item | Status |
|---|---|
| Firmware library (PlatformIO) + protocol v0 | ✅ `firmware/lib/RoboSimDevice`: protocol, channel (PID, trapezoid, limits, faults), device (P3-T1…T3), 82 native tests |
| Firmware on the PC, same tests as FakeDevice | ✅ `native_device` on a pseudo-terminal passes the shared conformance suite (P3-T4) |
| ESP32 port | 🟡 builds with 0 warnings on a **placeholder** board config (P3-T5); bench tests [HT-1…HT-6](HARDWARE_TESTS.md) wait for the PCB facts |
| Custom closed-loop stepper PCB integration | 🟡 waiting for the PCB facts (`NEEDS_HUMAN`) |
| Joint ↔ channel mapping, hardware profiles, `HardwareJoints` | ✅ (P3-T6, P3-T7) |
| Motion in hardware mode: enable, speed cap, jog, zero; limits and collision refused | ✅ backend (P3-T8) |
| *Enable motors*, speed, ghost robot, wizard step ④ (jog, flip, zero) | ✅ in the app, Playwright-tested against FakeDevice (P3-T9, P3-T10) |
| Real encoder feedback moving the 3D model | 🟡 works against FakeDevice and the PC firmware; on a real board after HT-6 |
| Watchdog, limits, fault latch, safe stop ([SAFETY](SAFETY.md)) | ✅ in the firmware and FakeDevice; 🟡 on a real board after HT-3…HT-5 |

## Phase 4: Universal hardware support · 🚧 in progress ([detailed plan](PLAN-phase-4.md))

| Item | Status |
|---|---|
| Wi-Fi / TCP transport ([ADR-0010](adr/0010-tcp-transport.md)) | 📋 |
| Firmware ports: STM32 Nucleo-F446RE, Raspberry Pi Pico, Arduino Mega 2560 | 📋 |
| The app follows the device's capabilities (`NOT_SUPPORTED`, network connect) | 📋 |
| Protocol conformance tool (`robotic-simulator conformance`) | 📋 |
| Path collision check (Phase 3 follow-up) | 📋 |

## Phase 5: Control and analysis · 📋

Telemetry graphs (uPlot) · PID tuning panel · step response (overshoot,
settling time) · tracking error · filtering (low-pass, Kalman) · data logging
and CSV export · system identification · binary protocol v1 if needed.

## Phase 6: Advanced robotics · 🔮

GLB meshes · STEP assembly import (keeping the hierarchy) · URDF import/export ·
ROS 2 bridge · robot editor UI · more robots and boards.

---

## Open decisions

| # | Question | Needed by | Status |
|---|---|---|---|
| 1 | Backend framework: FastAPI ([ADR-0005](adr/0005-backend-fastapi-websocket.md)) | Phase 1.5 Step 1 | ✅ Accepted |
| 2 | Device protocol v0 framing ([ADR-0007](adr/0007-device-protocol-v0-framing.md)) | Phase 2 | ✅ Accepted: JSON lines + CRC-16 |
| 3 | Project license: MIT or Apache-2.0 (software), and CERN-OHL for the PCB? | Before the first public release | Open |
| 4 | Serial I/O model ([ADR-0008](adr/0008-serial-io-asyncio.md)) | Phase 2 | ✅ Accepted: asyncio |
| 5 | A UI framework for the robot editor, or stay framework-free | Phase 6 | Open |
| 6 | Project or product name (repo is `Robotic_Simulator`; the Python package is `robotic_simulator`) | Before the first public release | Open |
| 7 | `CAPABILITIES` larger than one protocol line ([ADR-0009](adr/0009-capabilities-across-lines.md)) | Phase 2 | ✅ Accepted: continuation with `more` |
| 8 | Wi-Fi / TCP transport: plain TCP, one client, no authentication in v0 ([ADR-0010](adr/0010-tcp-transport.md)) | Phase 4 Step 1 | ✅ Accepted: option 1, for a trusted network |
