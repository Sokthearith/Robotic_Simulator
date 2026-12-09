<div align="center">

# 🤖 Robotic Simulator

**Describe a robot. Simulate it in 3D. Connect the real one.**

An open-source, beginner-friendly robotics platform: 3D visualization,
kinematics, simulation and hardware control in one local app.

![Status](https://img.shields.io/badge/status-early%20development-orange)
![Phase](https://img.shields.io/badge/phases-1%E2%80%938%20done%20in%20simulation-F97316)
![Python](https://img.shields.io/badge/python-3.11%2B-3776AB?logo=python&logoColor=white)
![TypeScript](https://img.shields.io/badge/frontend-Vite%20%2B%20TypeScript-3178C6?logo=typescript&logoColor=white)
![Three.js](https://img.shields.io/badge/3D-Three.js-000000?logo=threedotjs)

![The app: a 6-DOF arm in the Simulate place](docs/assets/workbench-simulate.png)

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

The app is one page with four places, as tabs in the top bar:

| Place | What you do there |
|---|---|
| **Build** | Make or change a robot: parts, D-H table, 3D preview, kinematic diagram, hardware setup |
| **Simulate** | Move the robot: tool target (IK), joint sliders (FK), paths, programs, jog, charts |
| **Hardware** | Connect a board, map joints to channels, enable the motors |
| **Lab** | Telemetry graphs, PID tuning, the motor lab, calibration (Advanced mode) |

**STOP** is in the top bar on every place (and on `Space`). `Ctrl`+`K` jumps
to any place, robot or action. Dark by default, with a light theme.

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
> experiment, with URDF import and export; a ROS 2 bridge is a future idea.

## 🚦 Status

| Feature | Status |
|---|---|
| 3D visualizer, dark and light themes, animation | ✅ Vite + TypeScript app, works offline |
| One app with four places (Build, Simulate, Hardware, Lab), Basic / Advanced, `Ctrl`+`K` quick jump | ✅ ([UI design guide](docs/UI_DESIGN.md)) |
| FK, IK, manual joint control | ✅ generic, in the Python backend, for any robot file |
| Motion programs, tool jog, workspace cloud, joint charts | ✅ in Simulate; programs run in the backend |
| Collision checking | ✅ backend check (in every state update) + browser highlight; colliding hardware moves refused |
| Any robot from a YAML file | ✅ |
| Python backend (FastAPI) | ✅ REST + WebSocket `/ws` |
| Serial discovery and device handshake | ✅ backend and WebSocket API, with a simulated device (Phase 2); connect wizard, STOP, fault banner and status bar in the app |
| Motion on hardware: *Enable motors*, jog, speed cap, ghost robot | ✅ tested against a simulated device and the firmware's PC build |
| Firmware library (C++, PlatformIO) | ✅ on the PC: unit tests and the conformance tool pass |
| Boards: ESP32 (USB and Wi-Fi), STM32 Nucleo-F446RE, Raspberry Pi Pico, Arduino Mega 2560 | 🟡 build in CI with example or placeholder wiring; not flashed yet, bench tests pending |
| Connect over Wi-Fi / TCP | ✅ backend, firmware (tested on the PC) and the wizard's **Network (Wi-Fi)** option; 🟡 ESP32 Wi-Fi bench test (HT-7) pending |
| Device conformance tool (`robotic-simulator conformance`) | ✅ test your own board ([how](docs/CONFORMANCE.md)) |
| ESP32 → CAN → MKS ODrive Mini, and a simple Arduino API | 🟡 tested against a simulated ODrive; bench tests pending ([wiring](docs/boards/esp32-can-odrive.md), [Arduino API](docs/ARDUINO_API.md)) |
| Telemetry graphs, PID tuning, step response, CSV, system identification | ✅ in the **Lab** place (Advanced mode), on the simulated device; 🟡 real boards pending |
| Motor lab and calibration wizard (wiring, direction, gear ratio, zero, limits, tuning) | ✅ in simulation; 🟡 bench tests (HT-30…HT-39) pending |
| Robot editor (the **Build** place, `/#/build`): builder, D-H table, 3D preview, kinematic diagram | ✅ build or change a robot in the browser ([how](docs/ROBOT_EDITOR.md)) |
| URDF import and export, GLB / STL / OBJ meshes | ✅ in the editor and the robot file |
| STEP import: your own CAD on the robot, each part assigned to a link | ✅ Build › Robot › *Import STEP…* |
| Hardware setup per joint: board, driver catalog, CAN, pins, dual encoders, RC servos, gear ratio; wiring diagram; sketch generator | ✅ at `/#/hardware/setup` and in Build's Hardware tab ([how](docs/HARDWARE_SETUP.md)); 🟡 a generated sketch on a real board (HT-20) pending |
| More robots: D-H 6-DOF, Cartesian gantry, `dclab_arm` (like the owner's bench) | ✅ in `robots/` |
| Binary device protocol (`bin1`), about 3× less bandwidth than v0 | ✅ backend and firmware, tested on the PC; 🟡 bench test (HT-22) pending |
| ROS 2 bridge | 🔮 future |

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

Your browser opens http://localhost:8000 on the **Simulate** place. Drag the
sphere in the 3D view or a slider on the left to move the tool, or pick a path
under *Play a path*. More in [Getting Started](docs/GETTING_STARTED.md).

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
| Contributors | [Architecture](docs/ARCHITECTURE.md) · [Roadmap](docs/ROADMAP.md) · [Development](docs/DEVELOPMENT.md) |
| Hardware people | [Safety](docs/SAFETY.md) · [Hardware abstraction](docs/HARDWARE_ABSTRACTION.md) · [Device protocol](docs/DEVICE_PROTOCOL.md) |
| UI people | [UI design guide](docs/UI_DESIGN.md) · [WebSocket API](docs/WEBSOCKET_API.md) |

## 🤝 Contributing

Ideas, bug reports, robots and board ports are welcome. See [CONTRIBUTING.md](CONTRIBUTING.md).

## 📄 License

To be decided before the first public release ([open decisions](docs/ROADMAP.md#open-decisions)).
