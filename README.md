<div align="center">

# Robotic Simulator

**Describe a robot. Simulate it in 3D. Connect the real one.**

![Status](https://img.shields.io/badge/status-early%20development-orange)
![Python](https://img.shields.io/badge/python-3.11%2B-3776AB?logo=python&logoColor=white)
![TypeScript](https://img.shields.io/badge/frontend-Vite%20%2B%20TypeScript-3178C6?logo=typescript&logoColor=white)
![Three.js](https://img.shields.io/badge/3D-Three.js-000000?logo=threedotjs)

![A 6-DOF arm in the simulator](docs/assets/workbench-simulate.png)

</div>

Robotic Simulator is an open-source robotics workbench that runs on your own
computer. You describe a robot in a small YAML file (or build it in the
browser), move it in a 3D view with forward and inverse kinematics, and then
drive the real machine through a microcontroller, using the same robot
description and the same view. It is built for learning and prototyping: a
beginner can move a robot within a minute, and the advanced tools stay out of
the way until they are needed.

It is not a replacement for ROS 2. It imports and exports URDF, and a ROS 2
bridge is a possible future addition.

## Features

**Simulation**
- Any serial robot from a YAML file: revolute and prismatic joints, D-H
  parameters, mimic joints, wall and ceiling mounts. Eleven example robots are
  included (6-DOF arms, SCARA, Cartesian gantry, polar, cylindrical and more).
- Forward kinematics and a generic inverse kinematics solver, with joint
  limits and reach checks.
- Collision checking on every update, with the touching parts highlighted.
- Demo paths, motion programs (joint and straight-line moves), tool jog,
  a workspace cloud and charts of the last move.

**Robot building**
- A browser editor: build from parts and templates or edit the D-H table, with
  a live 3D preview and a kinematic diagram.
- URDF import and export; GLB, STL and OBJ meshes; STEP import for your own
  CAD, with each part assigned to a link.

**Hardware**
- A connect wizard that finds boards over USB or Wi-Fi, maps joints to motor
  channels, and tests each joint before the motors are enabled.
- Per-joint hardware setup (board, motor driver, encoder, pins, gear ratio)
  with a wiring diagram and a generated firmware sketch.
- A C++ firmware library (PlatformIO) for ESP32, STM32 Nucleo-F446RE,
  Raspberry Pi Pico and Arduino Mega 2560, an ESP32 + CAN + ODrive setup, and
  a simple Arduino API.
- Live telemetry graphs, PID tuning, step-response analysis, a motor lab and
  a guided calibration wizard.
- Safety built in: motors start disabled, STOP is always on screen and on the
  `Space` key, and limits, watchdogs and fault handling run on the device.
  Read [SAFETY.md](docs/SAFETY.md) before connecting hardware.

## Project status

The project is in early development. Everything listed above works in
simulation and against the built-in simulated device, and is covered by
automated tests. The firmware builds and passes its tests on a PC, but **it
has not yet been verified on physical boards**; those bench tests are still
open. The [roadmap](docs/ROADMAP.md) tracks the status of each feature.

## Requirements

- Python 3.11 or newer
- Node.js 20 or newer (used once, to build the user interface)
- A modern browser

No hardware is needed for simulation.

## Installation

```bash
git clone https://github.com/Sokthearith/Robotic_Simulator.git && cd Robotic_Simulator
```

```bash
python3 -m venv .venv && source .venv/bin/activate && pip install -e backend
```

```bash
npm --prefix frontend ci && npm --prefix frontend run build
```

On Windows, activate the environment with `.venv\Scripts\activate`.

## Usage

Start the app:

```bash
robotic-simulator
```

Your browser opens http://localhost:8000. After the first install the app
runs offline; next time, activate `.venv` and run the same command.

**Move a robot.** Pick a robot in the top bar. Drag the sphere in the 3D view,
or the X / Y / Z sliders, and the solver moves the arm to follow. Switch to
*Move joints (FK)* to turn each joint yourself, or choose a demo path.

**Build your own.** Open **Build**, start from a template, change joints,
links or the tool, and press *Try in the simulator*. Robots are saved as YAML
files in `robots/`; the format is described in
[ROBOT_DESCRIPTION.md](docs/ROBOT_DESCRIPTION.md).

**Try hardware mode without hardware.** Press *Connect a device*, choose the
*Simulated device*, and follow the wizard: identify, map joints, test, enable.
The same steps apply to a real board.

**Use the advanced tools.** Press *Advanced* to show telemetry graphs, tuning,
the motor lab and calibration under **Lab**. `Ctrl`+`K` jumps to any place,
robot or action.

Useful options:

| Option | What it does |
|---|---|
| `--port PORT` | Serve on another port (default 8000) |
| `--no-browser` | Don't open a browser tab |
| `--robots-dir DIR` | Load robot files from another folder |
| `robotic-simulator conformance --help` | Check your own board against the device protocol |

The step-by-step guide is in [Getting Started](docs/GETTING_STARTED.md).

## How it works

```mermaid
flowchart LR
    F["Robot file<br/>robots/my_arm.yaml"] --> B
    subgraph App [Your computer]
        UI["Browser UI<br/>3D view, controls, graphs"] <-->|WebSocket| B["Python backend<br/>kinematics, sessions, devices"]
    end
    B -- "Simulation" --> S["Simulated joints"]
    B -- "Hardware" --> D["Microcontroller<br/>PID, encoders, safety"]
```

- **One robot description** feeds the viewer, the kinematics, the simulation
  and the hardware mapping.
- **Kinematics run in the Python backend.** The browser renders and takes
  input.
- **Real-time control runs on the microcontroller.** No control loop runs in
  the browser or the backend.
- **Simulation and hardware differ only in where joint positions come from**,
  so what you see in simulation is what the hardware mode uses.

More in [ARCHITECTURE.md](docs/ARCHITECTURE.md).

## Repository layout

| Folder | Contents |
|---|---|
| `backend/` | Python package: kinematics, collision, motion, sessions, device protocol, REST and WebSocket API |
| `frontend/` | Browser app: Vite, TypeScript, Three.js |
| `firmware/` | C++ device library and board examples (PlatformIO) |
| `robots/` | Example robot files and meshes |
| `profiles/` | Hardware profiles saved from the hardware setup |
| `docs/` | Guides, references and decision records |
| `legacy/` | Earlier prototypes, kept as reference and test baselines |

## Documentation

| Topic | Start with |
|---|---|
| First steps | [Getting Started](docs/GETTING_STARTED.md), [Glossary](docs/GLOSSARY.md) |
| Robots | [Robot description](docs/ROBOT_DESCRIPTION.md), [Robot editor](docs/ROBOT_EDITOR.md) |
| Hardware | [Safety](docs/SAFETY.md), [Hardware setup](docs/HARDWARE_SETUP.md), [Device protocol](docs/DEVICE_PROTOCOL.md), [Test your board](docs/CONFORMANCE.md) |
| Development | [Architecture](docs/ARCHITECTURE.md), [Development guide](docs/DEVELOPMENT.md), [WebSocket API](docs/WEBSOCKET_API.md), [UI design](docs/UI_DESIGN.md) |

The full index is in [docs/README.md](docs/README.md).

## Contributing

Bug reports, ideas, new robots and board ports are welcome. See
[CONTRIBUTING.md](CONTRIBUTING.md) and the
[development guide](docs/DEVELOPMENT.md) for setup, tests and conventions.

## License

To be decided before the first public release
([open decisions](docs/ROADMAP.md#open-decisions)).
