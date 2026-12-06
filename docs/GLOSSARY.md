# 📖 Glossary

Plain-language meanings of the words used in this project and its UI.

| Term | Meaning |
|---|---|
| **Link** | A rigid part of the robot, like an upper arm or a forearm. |
| **Joint** | Where two links meet and move relative to each other. |
| **Revolute joint** | A joint that rotates, like an elbow. Measured in radians (shown in degrees). |
| **Prismatic joint** | A joint that slides in a straight line, like a SCARA's up/down quill. Measured in metres (shown in mm). |
| **DOF** (degrees of freedom) | How many independent joints the robot has. A 6-DOF arm has 6. |
| **Base link** | The link fixed to the ground; everything else hangs off it. |
| **Frame** | A little coordinate system (X, Y, Z arrows) attached to a link. Drawn as red, green and blue arrows. |
| **Z-up** | Our convention: Z points up, X forward, Y left. Same as ROS and most CAD tools. |
| **TCP** (tool centre point) | The exact point on the robot's tool you care about, e.g. the fingertip centre. |
| **End effector** | The tool at the end of the arm (gripper, suction cup, pen) and its TCP frame. |
| **FK** (forward kinematics) | "If the joints are at these angles, where is the hand?" There is always exactly one answer. |
| **IK** (inverse kinematics) | "I want the hand *here*; what joint angles do that?" There may be zero, one or many answers. |
| **Workspace / reach** | All the places the TCP can get to. |
| **Joint limits** | The minimum and maximum each joint is allowed to move. |
| **Jacobian** | A table that says how fast the hand moves when each joint moves a little. Used by numerical IK. |
| **DLS** (damped least squares) | The numerical IK method we use: it nudges joints step by step towards the target and stays stable near awkward poses. |
| **Singularity** | A pose where the robot loses a direction of motion (e.g. an arm fully stretched). IK gets tricky near it. |
| **SCARA** | A robot with two horizontal rotating joints and a vertical slide. Common for pick-and-place. |
| **Collision / interference** | Two parts of the robot (or the robot and the floor) overlapping. |
| **Simulation mode** | The robot exists only on screen. Safe to try anything. |
| **Hardware mode** | The 3D robot shows (and commands) a real robot. |
| **Device / controller** | The microcontroller board (ESP32, STM32, …) that drives the motors. |
| **Channel** | One motor + its encoder on a device. The app *maps* each joint to a channel. |
| **Encoder** | A sensor that measures how far a motor has turned. Types include quadrature (AB/ABZ), magnetic SPI and I²C. |
| **Gear ratio** | How many motor turns make one joint turn. |
| **Zero offset** | The encoder reading that counts as the joint's "0". |
| **PID** | A feedback controller that runs on the microcontroller and drives the motor to the target position. |
| **Telemetry** | Measurements streamed from the device: position, velocity, error and more. |
| **Watchdog** | A safety timer on the device: if it doesn't hear from the computer in time, it stops the motors. |
| **E-stop** (emergency stop) | A physical button that cuts motor power. The software STOP button is **not** a replacement for it. |
| **Fault** | An error reported by the device (limit hit, encoder lost, overcurrent…). Motion stops until it's cleared. |
| **URDF** | The standard robot-description file format of ROS. Our format is similar and will be convertible. |
| **ROS 2** | The Robot Operating System, a big framework for professional robots. We aim to interoperate with it, not replace it. |
| **WebSocket** | A live two-way connection between the browser and the Python backend. |
| **ADR** | Architecture Decision Record: a short document explaining one design decision and why it was made. |
