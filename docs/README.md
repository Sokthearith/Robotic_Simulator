# 📚 Documentation

Pick the path that fits you.

## 🌱 I'm new to robotics
1. [Getting Started](GETTING_STARTED.md): run the simulator in 5 minutes
2. [Glossary](GLOSSARY.md): FK, IK, TCP, encoder… in plain words
3. [Robot Editor](ROBOT_EDITOR.md): build your own robot in the browser
4. [Robot Description](ROBOT_DESCRIPTION.md): the robot file behind it

## 🧑‍💻 I want to contribute
1. [Project Specification](PROJECT_SPEC.md): goals and requirements
2. [Architecture](ARCHITECTURE.md): how the pieces fit
3. [Roadmap](ROADMAP.md) → [Phase 7 plan](PLAN-phase-7.md) (🟡 closed in simulation with all areas A–G; bench tests HT-30…HT-39 are open). Phases 1.5–6 are closed; their status is in the roadmap
4. [Development Guide](DEVELOPMENT.md): setup, tests, conventions
5. [Decision Records](adr/): why things are the way they are

## 🔧 I'm working on hardware
1. [Safety](SAFETY.md): **read this first**
2. [Hardware Abstraction](HARDWARE_ABSTRACTION.md): motors, encoders, firmware library
3. [Device Protocol](DEVICE_PROTOCOL.md): messages between the backend and the microcontroller
4. [Hardware setup](HARDWARE_SETUP.md): pick board, pins and drivers per joint, and generate a sketch
   ([add a driver or board](ADDING_HARDWARE.md))
5. [Test your board](CONFORMANCE.md): the conformance tool
6. Board pages: [the owner's ESP32 + CAN + ODrive bench](boards/esp32-can-odrive.md),
   [STM32 Nucleo-F446RE](boards/stm32-nucleo-f446re.md),
   [Raspberry Pi Pico](boards/rp2040-pico.md), [Arduino Mega 2560](boards/arduino-mega2560.md)
7. [Bench tests](HARDWARE_TESTS.md) (owner only)

## 🎨 I'm working on the UI
1. [UI Design Guide](UI_DESIGN.md): layout, colours, components, accessibility
2. [Browser ↔ Backend API](WEBSOCKET_API.md)

## 📜 History
- [v4 Prototype Audit](V4_AUDIT.md): what the original prototype does and what changes

---

### All documents

| Document | Status | Summary |
|---|---|---|
| [PROJECT_SPEC](PROJECT_SPEC.md) | Stable | Goals, scope, requirements |
| [ARCHITECTURE](ARCHITECTURE.md) | Design | Layers, modules, data flow, extension points |
| [ROADMAP](ROADMAP.md) | Living | Phases, feature status, open decisions |
| [PLAN-phase-8](PLAN-phase-8.md) | 🟡 In progress | The new UI in the Studio direction: one app, four places (Build, Simulate, Hardware, Lab) |
| [PLAN-phase-7](PLAN-phase-7.md) | 🟡 Closed in simulation; lab + calibration follow-up | Parity with the owner's v7.4 prototype: motion and programs (simulator), robot builder, Simulation 2.0, hardware setup v2 with a wiring diagram, dual encoders, RC servos, motor lab, calibration wizard |
| [ROBOT_DESCRIPTION](ROBOT_DESCRIPTION.md) | 0.1, ✅ loader (Phase 1.5 Step 2); D-H, meshes, URDF (Phase 6) | Robot file format |
| [ROBOT_EDITOR](ROBOT_EDITOR.md) | ✅ (Phase 6) | Build a robot in the browser: D-H table, 3D preview, kinematic diagram, URDF |
| [HARDWARE_SETUP](HARDWARE_SETUP.md) | ✅ (Phase 6, v2 in Phase 7); 🟡 sketches not flashed | Per-joint hardware setup, the driver catalog, the wiring diagram, the sketch generator |
| [ADDING_HARDWARE](ADDING_HARDWARE.md) | ✅ (Phase 7) | Add a driver model, a motor kind or a board |
| [WEBSOCKET_API](WEBSOCKET_API.md) | ✅ §1–6, motion included (Phase 3) | Browser ↔ backend messages |
| [DEVICE_PROTOCOL](DEVICE_PROTOCOL.md) | ✅ v0 and `bin1`, host, FakeDevice and firmware; 🟡 `bin1` bench test | Backend ↔ device messages, framing, faults |
| [HARDWARE_ABSTRACTION](HARDWARE_ABSTRACTION.md) | ✅ backend, mapping, firmware library; 🟡 ESP32 bench tests | Joint API, mapping, firmware interfaces |
| [SAFETY](SAFETY.md) | ✅ backend and firmware; 🟡 bench tests on real hardware | Safety layers and rules |
| [UI_DESIGN](UI_DESIGN.md) | Partly applied | Visual and interaction design |
| [DEVELOPMENT](DEVELOPMENT.md) | Live | Tooling and workflow |
| [GETTING_STARTED](GETTING_STARTED.md) | ✅ (incl. motion in hardware mode) | Beginner guide |
| [HARDWARE_TESTS](HARDWARE_TESTS.md) | 📋 Waiting for the owner | Bench tests HT-1…HT-22 for real boards and the owner's ODrive bench |
| [CONFORMANCE](CONFORMANCE.md) | ✅ (Phase 4) | Test your own board with `robotic-simulator conformance` |
| [ARDUINO_API](ARDUINO_API.md) | 🟡 tested on the PC, not flashed | `#include <RoboSim.h>`: a robot in a few lines of Arduino code |
| [boards/](boards/) | 🟡 builds in CI, not flashed | One page per board: wiring, build, the bench tests that apply |
| [GLOSSARY](GLOSSARY.md) | Living | Terms |
| [V4_AUDIT](V4_AUDIT.md) | Snapshot | Prototype review |
| [adr/](adr/) | — | Decision records 0001–0030 (0011–0030 accepted by delegation or by the owner, 2026-12-08) |
