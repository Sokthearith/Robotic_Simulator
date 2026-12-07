# 📚 Documentation

Pick the path that fits you.

## 🌱 I'm new to robotics
1. [Getting Started](GETTING_STARTED.md): run the simulator in 5 minutes
2. [Glossary](GLOSSARY.md): FK, IK, TCP, encoder… in plain words
3. [Robot Description](ROBOT_DESCRIPTION.md): how to describe your own robot

## 🧑‍💻 I want to contribute
1. [Project Specification](PROJECT_SPEC.md): goals and requirements
2. [Architecture](ARCHITECTURE.md): how the pieces fit
3. [Roadmap](ROADMAP.md) → [current plan: Phase 4](PLAN-phase-4.md)
4. [Development Guide](DEVELOPMENT.md): setup, tests, conventions
5. [Decision Records](adr/): why things are the way they are

## 🔧 I'm working on hardware
1. [Safety](SAFETY.md): **read this first**
2. [Hardware Abstraction](HARDWARE_ABSTRACTION.md): motors, encoders, firmware library
3. [Device Protocol](DEVICE_PROTOCOL.md): messages between the backend and the microcontroller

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
| [PLAN-phase-4](PLAN-phase-4.md) | Active | Other boards, Wi-Fi/TCP, capability-driven app, conformance tool: steps, acceptance tests, task board |
| [PLAN-phase-3](PLAN-phase-3.md) | 🟡 Done in simulation | Firmware and motion on hardware: steps, acceptance tests, task board |
| [PLAN-phase-2](PLAN-phase-2.md) | ✅ Done | Hardware communication: steps, acceptance tests, task board |
| [PLAN-phase-1.5](PLAN-phase-1.5.md) | ✅ Done | Foundation: steps, tasks, acceptance tests |
| [ROBOT_DESCRIPTION](ROBOT_DESCRIPTION.md) | 0.1, ✅ loader (Phase 1.5 Step 2) | Robot file format |
| [WEBSOCKET_API](WEBSOCKET_API.md) | ✅ §1–6, motion included (Phase 3) | Browser ↔ backend messages |
| [DEVICE_PROTOCOL](DEVICE_PROTOCOL.md) | ✅ v0, host side + FakeDevice | Backend ↔ device messages, framing, faults |
| [HARDWARE_ABSTRACTION](HARDWARE_ABSTRACTION.md) | ✅ backend, mapping, firmware library; 🟡 ESP32 bench tests | Joint API, mapping, firmware interfaces |
| [SAFETY](SAFETY.md) | ✅ backend and firmware; 🟡 bench tests on real hardware | Safety layers and rules |
| [UI_DESIGN](UI_DESIGN.md) | Partly applied | Visual and interaction design |
| [DEVELOPMENT](DEVELOPMENT.md) | Live | Tooling and workflow |
| [GETTING_STARTED](GETTING_STARTED.md) | ✅ (incl. motion in hardware mode) | Beginner guide |
| [HARDWARE_TESTS](HARDWARE_TESTS.md) | 📋 Waiting for the owner | Bench tests HT-1…HT-6 for a real board |
| [GLOSSARY](GLOSSARY.md) | Living | Terms |
| [V4_AUDIT](V4_AUDIT.md) | Snapshot | Prototype review |
| [adr/](adr/) | — | Decision records 0001–0010 |
