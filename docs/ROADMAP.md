# 🗺️ Roadmap

**Legend:** ✅ implemented · 🟡 partial · 🚧 in progress · 📋 planned · 🔮 future

_Last updated: 2026-12-08_

```mermaid
flowchart LR
    P1["1 · Visualization<br/>🟡 v4 prototype"] --> P15["1.5 · Foundation<br/>✅ done"]
    P15 --> P2["2 · Local hardware comms<br/>✅ done"]
    P2 --> P3["3 · ESP32 firmware<br/>🟡 done in simulation"]
    P3 --> P4["4 · Universal hardware<br/>🟡 done in simulation"]
    P4 --> P5["5 · Control & analysis<br/>+ ODrive CAN · 🟡 done in simulation"]
    P4 --> P6["6 · Robot editor · URDF · GLB<br/>🟡 done in simulation"]
    P5 --> P7["7 · v7.4 parity<br/>📋 planned"]
    P6 --> P7
    style P7 fill:#4F46E5,color:#fff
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
| The owner's hardware | Not a custom stepper PCB, as first guessed: it is **ESP32 → CAN → MKS ODrive Mini** (owner, 2026-12-08; [wiring](boards/esp32-can-odrive.md)). Its driver is Phase 5; the stepper path stays as a generic option |
| Joint ↔ channel mapping, hardware profiles, `HardwareJoints` | ✅ (P3-T6, P3-T7) |
| Motion in hardware mode: enable, speed cap, jog, zero; limits and collision refused | ✅ backend (P3-T8) |
| *Enable motors*, speed, ghost robot, wizard step ④ (jog, flip, zero) | ✅ in the app, Playwright-tested against FakeDevice (P3-T9, P3-T10) |
| Real encoder feedback moving the 3D model | 🟡 works against FakeDevice and the PC firmware; on a real board after HT-6 |
| Watchdog, limits, fault latch, safe stop ([SAFETY](SAFETY.md)) | ✅ in the firmware and FakeDevice; 🟡 on a real board after HT-3…HT-5 |

## Phase 4: Universal hardware support · 🟡 done in simulation; bench tests HT-1…HT-9 on the new boards pending ([detailed plan](PLAN-phase-4.md))

| Item | Status |
|---|---|
| Wi-Fi / TCP transport ([ADR-0010](adr/0010-tcp-transport.md)) | ✅ backend, FakeDevice and the firmware's PC build (P4-T1, P4-T4); 🟡 `esp32_placeholder_wifi` builds, bench test HT-7 pending |
| Firmware ports: STM32 Nucleo-F446RE, Raspberry Pi Pico, Arduino Mega 2560 | 🟡 build in CI with 0 library warnings and example wiring ([boards](boards/)); not flashed, HT-1…HT-9 pending (P4-T2, P4-T5…T7) |
| The app follows the device's capabilities (`NOT_SUPPORTED`, network connect) | ✅ backend checks and a smaller FakeDevice (P4-T8); the wizard's network connect and capability-driven controls (P4-T9) |
| Protocol conformance tool (`robotic-simulator conformance`) | ✅ levels `protocol` and `motion`, JSON report; passes against FakeDevice and `native_device` over pty and TCP (P4-T10, [CONFORMANCE.md](CONFORMANCE.md)) |
| Path collision check (Phase 3 follow-up) | ✅ moves are synchronized (P4-H1) and checked along the motion the device is predicted to make (P4-T3, P4-H3) |

Phases 5 and 6 run **in parallel** (owner, 2026-12-08); their plans share no file.

## Phase 5: Control and analysis · 🟡 done in simulation, bench tests pending ([detailed plan](PLAN-phase-5.md))

| Item | Status |
|---|---|
| Contracts: the control and analysis WebSocket messages, `SET_GAINS` and the `DRIVER` fault in protocol v0, stubs for both phases | ✅ P5-T1 (every request has its handler since P5-T6) |
| Telemetry graphs (uPlot), PID panel with live gains ([ADR-0011](adr/0011-live-gain-tuning.md)) | ✅ the telemetry dock (P5-T7) and the PID panel with confirm and restore (P5-T8), on FakeDevice; 🟡 real boards: HT-13 |
| Step response (overshoot, settling time), tracking error ([ADR-0013](adr/0013-step-test-through-the-motion-path.md)) | ✅ the math (P5-T2), `hw.step` (P5-T6) and the panel (P5-T8) |
| Filters (low-pass, Kalman), recordings and CSV export, system identification ([ADR-0012](adr/0012-telemetry-recording-and-analysis.md)) | ✅ the math (P5-T2, P5-T3), the recorder and CSV (P5-T5), the requests (P5-T6) and the panel (P5-T8); 🟡 on real data: HT-14 |
| FakeDevice with simulated motor dynamics and PID | ✅ P5-T4 (+ P5-H1) |
| ODrive (MKS ODrive Mini) over CAN from the ESP32, TWAI and MCP2515, with a simulated ODrive ([ADR-0014](adr/0014-odrive-can-channel.md)) | 🟡 `ODriveChannel`, both CAN back ends, `esp32_odrive` and `native_device --odrive` (P5-T10, P5-T11): native tests and the conformance suite pass against the simulated ODrive; not flashed yet, bench tests HT-10…HT-12 pending |
| A simple Arduino API on top of the library ([ADR-0015](adr/0015-simple-arduino-api.md)) | 🟡 `RoboSim.h`, three examples and [ARDUINO_API.md](ARDUINO_API.md) (P5-T12); on the PC the `01_ODriveCAN` sketch passes the conformance suite at both levels; the ESP32 builds are not flashed yet |
| *Enable motors* requires homing ([SAFETY.md](SAFETY.md) rule 8, `HW_NOT_HOMED`; owner decision, 2026-12-08) | ✅ #104 |
| Binary protocol v1 | ➡️ moved to Phase 6: P5-T9 measured v0 at 73 % of a 921,600 baud link for 500 Hz × 2 channels × 3 fields (rule: ≤ 50 %) |

## Phase 6: Robot editor, URDF and meshes · 🟡 done in simulation, bench tests pending ([detailed plan](PLAN-phase-6.md))

| Item | Status |
|---|---|
| D-H parameters and GLB meshes in the robot file ([ADR-0017](adr/0017-dh-parameters-in-the-robot-description.md)) | ✅ P6-T1, P6-T2 (+ P6-H1) |
| Robot editor page (`/editor.html`): joint table, 3D preview, Save / Save as, unsaved-changes guard ([ADR-0016](adr/0016-robot-editor-ui.md), [ROBOT_EDITOR.md](ROBOT_EDITOR.md)) | ✅ the backend (P6-T6) and the page (P6-T7) |
| Kinematic diagram: side, front and top views with standard symbols | ✅ P6-T8 |
| GLB meshes; URDF import and export ([ADR-0018](adr/0018-glb-meshes-and-urdf.md)) | ✅ meshes (P6-T5), import (P6-T3, + P6-H1), export (P6-T4), in the editor (P6-T7) |
| Per-joint hardware setup from capabilities and a catalog; sketch generation ([ADR-0019](adr/0019-editor-files-and-hardware-setup.md), [HARDWARE_SETUP.md](HARDWARE_SETUP.md)) | ✅ catalog, pin checks and sketch (P6-T9), the Hardware tab (P6-T10); 🟡 the sketch on a real board: HT-20 |
| More robots: `dh_6dof`, `cartesian_gantry`, `dclab_arm` | ✅ P6-T11; 🟡 `dclab_arm` on the real arm: HT-21 |
| Binary protocol v1 (`bin1`): COBS frames, fixed structs for the fast messages, v0 fallback ([ADR-0020](adr/0020-binary-protocol-v1.md)) | 🟡 host side (P6-T12) and firmware (P6-T13), tested on the PC: 22.2 % of a 921,600 baud link for 2 channels × 3 fields at 500 Hz (v0: 73 %); not flashed yet, bench test HT-22 pending |

## Phase 7: Parity with the owner's v7.4 prototype · 🟡 in progress ([detailed plan](PLAN-phase-7.md))

Brings the owner's v7.4 prototype (`legacy/v7.4/`, reference only) into our
architecture: math in Python, loops on the device, settings in the profile.
Starts when the owner says go.

| Item | Status |
|---|---|
| Contracts: WebSocket and REST stubs, device protocol additions, `robot-description/0.2`, `hardware-profile/0.2`, `program-0.1` | 📋 P7-T1 |
| Motion in the backend: trapezoid/quintic moves, Cartesian linear moves, programs (**simulator only**, owner), tool jog in world/tool frame, workspace sampling and reach ([ADR-0030](adr/0030-motion-programs-in-the-backend.md)) | 📋 P7-T2, T3, T4 |
| Robot file 0.2: wall/ceiling mounts, mimic joints; STL/OBJ converted to GLB on URDF import; capsule collision for editor-made robots ([ADR-0021](adr/0021-mesh-formats-and-collision-capsules.md), [0022](adr/0022-mimic-joints.md), [0024](adr/0024-robot-mounts.md)) | 📋 P7-T5, T6, T7 |
| Simulation 2.0 in the main app: program tab, charts of the last move + CSV, tool jog, workspace cloud, view controls (ortho, presets, edges, PNG), drag the IK target, collision HUD with depth | 📋 P7-T8…T11 |
| Robot builder as the editor's start view: templates, parts and modules, end effectors, mounts, styles, paint, CAD-style parts, stat bars, undo/redo, *Try in the simulator* ([ADR-0023](adr/0023-robot-builder-in-the-editor.md)) | 📋 P7-T12, T13, T14 |
| Hardware setup v2: driver catalog with architectures and motor types, power and level-shifter checks, live wiring diagram, collapsible panels, sketches for every supported driver | 📋 P7-T15…T18 |
| Firmware and protocol: two encoders per joint, RC servo and encoder-only channels, AS5047/AS5600, dual-PWM DC drivers, `GET_GAINS`, `TEST_MOVE` ([ADR-0025](adr/0025-dual-encoders-per-joint.md), [0026](adr/0026-rc-servo-and-encoder-only-channels.md)) | 📋 P7-T19…T22; bench tests HT-30…HT-35 |
| Motor lab: 2–60 s window, encoder compare (backlash, drift, gear check), step IAE, hints and run overlay, test patterns, telemetry rate from baud; tuned gains saved to the profile ([ADR-0027](adr/0027-settings-saved-to-the-profile.md)) | 📋 P7-T23, T24 |
| Calibration wizard: wiring, direction, gear ratio, travel limits, first tuning, save to the profile, "✓ calibrated"; SAFETY.md rules 11 (bench motions) and 12 (RC servos), approved by the owner ([ADR-0029](adr/0029-calibration-moves-and-automatic-tuning.md)) | 📋 P7-T25, T26; HT-36, HT-37 |
| Power-on pose zeroing (v7.4) | Not adopted ([ADR-0028](adr/0028-no-power-on-pose-zeroing.md), SAFETY.md rule 8) |

## Future · 🔮

| Item | Status |
|---|---|
| STEP assembly import (keeping the hierarchy) | 🔮 cut from Phase 6 (owner, 2026-12-08) |
| ROS 2 bridge | 🔮 cut from Phase 6 (owner, 2026-12-08) |

---

## Open decisions

| # | Question | Needed by | Status |
|---|---|---|---|
| 1 | Backend framework: FastAPI ([ADR-0005](adr/0005-backend-fastapi-websocket.md)) | Phase 1.5 Step 1 | ✅ Accepted |
| 2 | Device protocol v0 framing ([ADR-0007](adr/0007-device-protocol-v0-framing.md)) | Phase 2 | ✅ Accepted: JSON lines + CRC-16 |
| 3 | Project license: MIT or Apache-2.0 (software), and CERN-OHL for the PCB? | Before the first public release | Open |
| 4 | Serial I/O model ([ADR-0008](adr/0008-serial-io-asyncio.md)) | Phase 2 | ✅ Accepted: asyncio |
| 5 | A UI framework for the robot editor, or stay framework-free ([ADR-0016](adr/0016-robot-editor-ui.md)) | Phase 6 | ✅ Accepted by delegation: framework-free, on its own page |
| 6 | Project or product name (repo is `Robotic_Simulator`; the Python package is `robotic_simulator`) | Before the first public release | Open |
| 7 | `CAPABILITIES` larger than one protocol line ([ADR-0009](adr/0009-capabilities-across-lines.md)) | Phase 2 | ✅ Accepted: continuation with `more` |
| 8 | Wi-Fi / TCP transport: plain TCP, one client, no authentication in v0 ([ADR-0010](adr/0010-tcp-transport.md)) | Phase 4 Step 1 | ✅ Accepted: option 1, for a trusted network |
| 9 | Live gain tuning ([ADR-0011](adr/0011-live-gain-tuning.md)) | Phase 5 | ✅ Accepted by delegation: `SET_GAINS` |
| 10 | Telemetry recording and analysis ([ADR-0012](adr/0012-telemetry-recording-and-analysis.md)) | Phase 5 | ✅ Accepted by delegation: in the backend, numpy only |
| 11 | Step test ([ADR-0013](adr/0013-step-test-through-the-motion-path.md)) | Phase 5 | ✅ Accepted by delegation: through the normal motion path |
| 12 | ODrive over CAN ([ADR-0014](adr/0014-odrive-can-channel.md)) | Phase 5 | ✅ Accepted by delegation: an `ODriveChannel` on the ESP32 |
| 13 | Simple Arduino API ([ADR-0015](adr/0015-simple-arduino-api.md)) | Phase 5 | ✅ Accepted by delegation: a thin builder; gear ratio and limits stay on the host |
| 14 | D-H in the robot description ([ADR-0017](adr/0017-dh-parameters-in-the-robot-description.md)) | Phase 6 | ✅ Accepted by delegation: standard D-H rows, converted by the loader |
| 15 | Meshes and URDF ([ADR-0018](adr/0018-glb-meshes-and-urdf.md)) | Phase 6 | ✅ Accepted by delegation: GLB only; a URDF subset, no xacro |
| 16 | Editor files and hardware setup ([ADR-0019](adr/0019-editor-files-and-hardware-setup.md)) | Phase 6 | ✅ Accepted by delegation: a user data folder; a backend catalog |
| 17 | Binary protocol v1 ([ADR-0020](adr/0020-binary-protocol-v1.md)) | Phase 6 | ✅ Accepted by delegation: COBS frames; structs for the fast messages, v0 JSON body for the rest |
| 18 | Mesh formats and collision for meshes and builder parts ([ADR-0021](adr/0021-mesh-formats-and-collision-capsules.md)) | Phase 7 | ✅ Accepted by delegation: GLB native; STL/OBJ converted on import; DAE warned; `capsule` collision |
| 19 | Mimic joints ([ADR-0022](adr/0022-mimic-joints.md)) | Phase 7 | ✅ Accepted by delegation: in the model and URDF, never a hardware channel |
| 20 | Where the robot builder lives ([ADR-0023](adr/0023-robot-builder-in-the-editor.md), amends ADR-0016) | Phase 7 | ✅ Accepted by delegation: the editor's start view, framework-free in modules; *Try in the simulator* |
| 21 | Wall and ceiling mounts ([ADR-0024](adr/0024-robot-mounts.md)) | Phase 7 | ✅ Accepted by delegation: a `mount` block, `robot-description/0.2` |
| 22 | Two encoders per joint ([ADR-0025](adr/0025-dual-encoders-per-joint.md)) | Phase 7 | ✅ Accepted by delegation: `encoder2`, `pid_source`, `pos2`, additive |
| 23 | RC servo and encoder-only channels ([ADR-0026](adr/0026-rc-servo-and-encoder-only-channels.md)) | Phase 7 | ✅ Accepted; **owner (2026-12-08):** servos allowed with a warning dialog before every enable, servos count as homed (SAFETY.md rule 12) |
| 24 | Where tuned and calibrated settings are saved ([ADR-0027](adr/0027-settings-saved-to-the-profile.md)) | Phase 7 | ✅ **Owner (2026-12-08):** the hardware profile on the computer, no board flash |
| 25 | Power-on pose zeroing ([ADR-0028](adr/0028-no-power-on-pose-zeroing.md)) | Phase 7 | ✅ Accepted by delegation: not adopted |
| 26 | Calibration moves and automatic tuning on real motors ([ADR-0029](adr/0029-calibration-moves-and-automatic-tuning.md)) | Phase 7 | ✅ **Owner (2026-12-08):** allowed with limits: bench confirmation and E-stop in reach, ≤ 15°, ≤ 25 % speed, tuning stops on overshoot, > 10× asks (SAFETY.md rule 11) |
| 27 | Programs on real hardware ([ADR-0030](adr/0030-motion-programs-in-the-backend.md)) | Phase 7 | ✅ **Owner (2026-12-08):** simulator only; on hardware, one target at a time |
| 28 | Lab test patterns on real motors: bench motions under rule 11, or simulator only like programs? | Phase 7 (P7-T23) | Open: the plan's default is rule 11 (ADR-0029); the owner may say simulator only |

Decisions "accepted by delegation" were taken by window 1 (Phases 5–6) or
the coordinator (Phase 7) under the owner's instruction of 2026-12-08; the
owner may overrule any of them.
