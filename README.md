<div align="center">

# 🤖 Robotic Simulator

**Describe a robot. Simulate it in 3D. Connect the real one.**

An open-source, beginner-friendly robotics platform: 3D visualization,
kinematics, simulation and hardware control in one local app.

![Status](https://img.shields.io/badge/status-early%20development-orange)
![Phase](https://img.shields.io/badge/phase-2%20hardware%20comms-4F46E5)
![Python](https://img.shields.io/badge/python-3.11%2B-3776AB?logo=python&logoColor=white)
![TypeScript](https://img.shields.io/badge/frontend-Vite%20%2B%20TypeScript-3178C6?logo=typescript&logoColor=white)
![Three.js](https://img.shields.io/badge/3D-Three.js-000000?logo=threedotjs)

![The v4 prototype: a 6-DOF arm and a SCARA robot](docs/assets/v4-folded-poses.png)

[Getting Started](docs/GETTING_STARTED.md) ·
[Docs](docs/README.md) ·
[Roadmap](docs/ROADMAP.md) ·
[Architecture](docs/ARCHITECTURE.md) ·
[Contributing](CONTRIBUTING.md)

</div>

---

## ✨ What it does

| | Simulation mode | Hardware mode |
|---|---|---|
| **You need** | Just a computer | A microcontroller (ESP32, STM32, …) + motors |
| **You can** | Build a robot from a file, move joints, solve IK, play paths, check collisions | Find your board, map motors to joints, command motion, see real encoder feedback |
| **The 3D view shows** | The simulated robot | The **real** robot, live, plus a ghost of the target |

Both modes use the **same robot description and the same 3D view**. Only the
source of joint positions changes.

```mermaid
flowchart LR
    F["📄 Robot file<br/>robots/my_arm.yaml"] --> B
    subgraph App [Your computer]
        UI["🖥️ Browser UI<br/>3D view · sliders · graphs"] <-->|WebSocket| B["🐍 Python backend<br/>kinematics · sessions · devices"]
    end
    B -- "Simulation" --> S["🧮 Simulated joints"]
    B -- "Hardware" --> D["🔌 Microcontroller<br/>PID · encoders · safety"]
```

> **Not a ROS 2 replacement.** It's a friendlier place to learn, prototype and
> experiment, with URDF / ROS 2 interoperability planned.

## 🚦 Status

| Feature | Status |
|---|---|
| 3D visualizer, themes, animation | ✅ Vite + TypeScript app, works offline |
| FK, IK, manual joint control | ✅ generic, in the Python backend, for any robot file |
| Collision checking | ✅ backend check (in every state update) + browser highlight; colliding hardware moves refused |
| Any robot from a YAML file | ✅ |
| Python backend (FastAPI) | ✅ REST + WebSocket `/ws` |
| Serial discovery and device handshake | ✅ backend and WebSocket API, with a simulated device (Phase 2); connect wizard, STOP, fault banner and status bar in the app |
| Motion on hardware: *Enable motors*, jog, speed cap, ghost robot | ✅ tested against a simulated device and the firmware's PC build |
| ESP32 firmware + custom stepper PCB | 🟡 firmware library ✅; ESP32 builds on a placeholder board, bench tests wait for the PCB facts |
| STM32 / RP2040 / Arduino | 📋 Phase 4 |
| Telemetry graphs, PID tuning | 📋 Phase 5 |
| CAD import, URDF, ROS 2 | 🔮 Phase 6 |

✅ implemented · 🟡 partial · 📋 planned · 🔮 future. Details are in the [roadmap](docs/ROADMAP.md).

## 🚀 Quick start

You need Python 3.11+ and, to build the UI once from a git checkout, Node.js 20+.

```bash
git clone https://github.com/Sokthearith/Robotic_Simulator.git && cd Robotic_Simulator
```

```bash
python3 -m venv .venv && source .venv/bin/activate && pip install -e backend
```

```bash
npm --prefix frontend ci && npm --prefix frontend run build
```

```bash
robotic-simulator
```

Your browser opens http://localhost:8000. Drag the sliders, move the IK
target, press play. More in [Getting Started](docs/GETTING_STARTED.md).

## 🧭 Design principles

- **Beginner-first:** a robot moves within 30 seconds; advanced tools appear only when you ask.
- **Modular:** viewer, kinematics, transport, protocol and firmware are separate and replaceable.
- **Hardware-independent:** any board that speaks the [device protocol](docs/DEVICE_PROTOCOL.md) works.
- **Safe:** limits, watchdogs and fault handling on the device. [Read SAFETY.md](docs/SAFETY.md).
- **Real-time where it belongs:** control loops run on the microcontroller, never in the browser.

## 📚 Documentation

| For… | Start with |
|---|---|
| Beginners | [Getting Started](docs/GETTING_STARTED.md) · [Glossary](docs/GLOSSARY.md) |
| Contributors | [Architecture](docs/ARCHITECTURE.md) · [Phase 2 plan](docs/PLAN-phase-2.md) · [Development](docs/DEVELOPMENT.md) |
| Hardware people | [Safety](docs/SAFETY.md) · [Hardware abstraction](docs/HARDWARE_ABSTRACTION.md) · [Device protocol](docs/DEVICE_PROTOCOL.md) |
| UI people | [UI design guide](docs/UI_DESIGN.md) · [WebSocket API](docs/WEBSOCKET_API.md) |

## 🤝 Contributing

Ideas, bug reports, robots and board ports are welcome. See [CONTRIBUTING.md](CONTRIBUTING.md).

## 📄 License

To be decided before the first public release ([open decisions](docs/ROADMAP.md#open-decisions)).
