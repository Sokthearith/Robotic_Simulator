# Project Master Specification: Modular Robotics Development Platform

> The project owner's original requirements, kept as the source of truth for
> goals and scope. How they are met is in [ARCHITECTURE.md](ARCHITECTURE.md);
> when they are scheduled is in [ROADMAP.md](ROADMAP.md).

## 1. Overview

An open-source, modular robotics development platform that makes robotics
development easier for beginners while staying extensible for advanced users
and researchers. It integrates:

- 3D robot visualization
- Robot configuration and joint management
- Forward kinematics (FK) and inverse kinematics (IK)
- Virtual robot simulation
- Physical robot hardware communication
- Motor and encoder integration
- Control-system experimentation
- Real-time telemetry and data visualization

Main objective: reduce the complexity of getting started. In one environment,
users can create a robot model, simulate its movement, configure hardware,
connect a physical robot, and experiment with control systems.

This is **not** a replacement for ROS 2. It is a more approachable integrated
environment for education, prototyping and experiments, with possible ROS 2
interoperability later.

## 2. Design philosophy

- **Modular architecture:** every major subsystem is independent and replaceable.
- **Hardware independence:** not designed around one microcontroller or motor controller.
- **Simulation independence:** the visualizer works without physical hardware.
- **Beginner-friendly:** basic robotics needs no advanced configuration.
- **Advanced extensibility:** advanced control, telemetry, filtering and analysis are optional.
- **Reusability:** hardware interfaces and software components are reusable across projects.
- **Separation of concerns:** visualization, kinematics, communication, hardware drivers and control logic stay separate.
- **Safety:** physical motor control includes limits, watchdogs, fault handling and emergency stop.

## 3. System architecture

### A. Frontend (browser application)
Main UI, 3D visualization, robot model configuration, link and joint
management, FK/IK (interaction; computation is in the backend per
[ADR-0001](adr/0001-kinematics-in-python-backend.md)), virtual simulation,
manual joint control, hardware connection UI, live telemetry and graphs,
robot configuration management. It does **not** implement low-level motor
control or real-time feedback loops.

### B. Local backend (Python)
Runs locally on the user's computer. It manages hardware connections,
discovers serial ports, connects and disconnects devices, handles USB serial
(and other transports later), provides a WebSocket API to the frontend,
validates messages, manages hardware configurations, distributes sensor
feedback, and does device identification and capability discovery
(PySerial where appropriate).

### C. Communication layer
WebSocket between the browser and the backend. The backend talks to hardware
through interchangeable transport adapters: USB serial, Wi-Fi/TCP, CAN bus
(future), RS-485 (future). Transport is independent of the application-level
protocol.

### D. Embedded hardware layer
Supports several microcontroller families: ESP32, STM32, Arduino-compatible,
RP2040, custom boards. Each implements a common protocol and exposes its
capabilities. Firmware is responsible for motor commands, encoder reading,
real-time feedback control, PID execution, sensor acquisition, motion limits,
watchdogs, fault detection and safe stopping. **Real-time control runs on the
microcontroller, never in the browser.**

## 4. Hardware abstraction and communication protocol

A universal hardware interface. The frontend and backend don't need to know
how a particular motor driver works inside. Common device messages:

| Message | Purpose |
|---|---|
| `HELLO` | Identify the controller |
| `GET_CAPABILITIES` | Discover available functionality |
| `GET_STATUS` | Retrieve device status |
| `CONFIGURE_JOINT` | Configure a joint |
| `SET_POSITION` | Command a target position |
| `SET_VELOCITY` | Command velocity |
| `GET_FEEDBACK` | Retrieve sensor feedback |
| `TELEMETRY` | Stream measurements |
| `STOP` | Request a safe stop |

The protocol supports device identification, firmware version, joint
identification, motor and encoder configuration, position and velocity
feedback, fault reporting, and capability discovery. It is versioned, with
robust framing, checksums, timeouts, acknowledgements and error handling.
JSON is allowed at first for development and debugging, with room for a more
compact binary format later. Detailed design: [DEVICE_PROTOCOL.md](DEVICE_PROTOCOL.md).

## 5. Motor and encoder abstraction

Motors and encoders have independent abstractions. Motor interfaces support
different motor technologies and drivers. Encoder interfaces support AB
quadrature, ABZ incremental, SPI magnetic, I²C, and other feedback devices.
An encoder is configured **once** (type, connection, resolution, parameters),
not on every read. A joint combines its mechanical configuration with its
motor and feedback interfaces. The public API is hardware-independent:

```python
joint.set_target_position(90.0)
position = joint.get_position()
velocity = joint.get_velocity()
```

Detailed design: [HARDWARE_ABSTRACTION.md](HARDWARE_ABSTRACTION.md).

## 6. Robot model and kinematics

A universal robot description with links, joints, joint types, parent/child
relationships, coordinate frames, joint axes, joint limits, zero offsets, gear
ratios, visual geometry, collision geometry and hardware mapping. It supports
single-axis, two-axis, SCARA, serial manipulators, multi-DOF arms, branched
structures and multiple end effectors, without being hardcoded around any one
configuration. The same description is used by the visualizer, kinematics
engine, simulator and hardware layer. Detailed design:
[ROBOT_DESCRIPTION.md](ROBOT_DESCRIPTION.md).

## 7. Two operating environments

**Simulation mode** (no hardware): create robot configurations, visualize,
move joints manually, run FK and IK, animate, experiment with simulated motion,
test configurations.

**Hardware mode:** discover devices, select interfaces, connect and disconnect,
identify the controller, read firmware and capabilities, configure motors and
encoders, map motors to joints, send motion commands, receive encoder
feedback, visualize the physical robot in real time, monitor faults and
communication status.

Users can build and configure robot models before connecting hardware. Both
modes share the same robot description and visualization. The only difference
is the source of joint commands and feedback.

## 8. Control systems and experimental tools (optional)

PID configuration and tuning, system identification, step response,
overshoot, settling time, tracking error, velocity analysis, Kalman and other
filtering, live telemetry, data logging and graphical analysis. Displayed
values include target and actual position, position error, velocity, motor
current, PID output and filtered estimates, each where the controller supports
it. The frontend visualizes and analyzes; real-time loops run on the embedded
controller. These tools must not complicate the beginner workflow.

## 9. Future CAD and ROS 2 integration (not in the first release)

CAD: import assemblies, preserve hierarchy, define links, joints, axes, frames
and limits, and associate geometry with the robot description. Formats: STEP
for CAD import, GLB for web visualization, URDF for robot descriptions and
ROS 2. Don't flatten an assembly into one mesh when its link hierarchy is
needed. ROS 2: URDF import/export and interoperability.

## 10. Development priorities

1. **Visualization:** finish the 3D visualizer, movement and animation, FK/IK,
   manual control, a reusable robot description.
2. **Local hardware communication:** Python localhost backend, WebSocket,
   serial discovery, connect/disconnect, basic handshake.
3. **Embedded integration:** protocol on ESP32, reusable firmware library,
   custom closed-loop stepper controller PCB, one motor and encoder, encoder
   feedback in the browser. *(2026-12-08: the owner's real bench is an ESP32
   → CAN → MKS ODrive Mini, not a stepper PCB; its driver is in Phase 5. See
   [boards/esp32-can-odrive.md](boards/esp32-can-odrive.md).)*
4. **Universal hardware support:** hardware abstraction API, STM32 reference,
   Arduino example, capability discovery, separate transport, protocol and drivers.
5. **Control and analysis:** telemetry, live graphs, PID experiments,
   filtering and logging, system identification.
6. **Advanced robotics:** CAD import, better robot configuration, ROS 2
   interoperability, more robot and hardware support.

## 11–12. Status and development rules

Current status is tracked in [ROADMAP.md](ROADMAP.md). Rules for AI-assisted
and human development are in [`CLAUDE.md`](../CLAUDE.md) and
[DEVELOPMENT.md](DEVELOPMENT.md).

## Overall goal

An open-source robotics environment where a beginner can create and simulate
a robot without hardware, then connect a physical robot using different
microcontrollers and motor controllers, without rebuilding the software.
Simple to start, modular enough to extend, capable enough for real
engineering experiments and research.
