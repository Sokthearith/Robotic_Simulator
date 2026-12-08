# DC_LAB Robotic Studio — version 7.4

## New in version 7.4: hardware architectures, driver catalog and wiring diagrams

Hardware control has a new **Joint hardware & wiring** panel (under the joints table). For each joint:

1. **Architecture** – *CAN motor driver* (MCU ↔ transceiver ↔ CAN bus ↔ ODrive → motor), *MCU-controlled driver* (MCU GPIO/PWM → driver → motor), *Direct* (MCU signal → a motor **module** with its own driver: RC servos only), or *Encoder only*.
2. **Motor type** – BLDC, stepper, brushed DC, RC servo. Impossible combinations are greyed out with the reason (e.g. a DC motor can never go straight on MCU pins).
3. **Driver** – only compatible ones: ODrive / MKS ODrive Mini (CAN), Pololu A4988, Pololu DRV8825, BTT TMC2209, TB6612FNG, Adafruit DRV8871, Cytron MD10C, L298N, BTS7960 (IBT-2), SimpleFOC Mini (planned), TowerPro SG90 / MG996R and generic RC servos. Each shows its logic and motor-supply limits, which firmware path drives it, and the source the numbers come from.
4. **Pin mapping** – every signal the driver needs (STEP/DIR/EN, PWM/DIR, IN1/IN2, RPWM/LPWM, servo signal, IN1-3/EN, Hall A/B/C, encoder A/B, CAN TX/RX), mapped to MCU pins filtered by capability (outputs never on input-only pins, flash/USB pins blocked, strapping pins flagged).
5. **Power & settings** – motor supply voltage checked against the driver's range, level shifter for 5 V-logic drivers, servo pulse range and travel, ODrive motor feedback (A/B/Z, SPI, Hall).

Validation messages appear next to the joint, and **Send to board** stays blocked while there are errors. The **wiring diagram** updates with every choice: motor power, logic power, signals, CAN, feedback and ground are drawn as separate kinds of wire, and unmapped pins as dashed red lines.

| CAN (ODrive) | MCU → A4988 → stepper | MCU → BTS7960 → DC | Direct RC servo |
|---|---|---|---|
| ![CAN](docs/v7.4_wiring_odrive_can.png) | ![A4988](docs/v7.4_wiring_stepper_a4988.png) | ![BTS7960](docs/v7.4_wiring_dc_bts7960.png) | ![Servo](docs/v7.4_wiring_servo_direct.png) |

**Compatibility:** existing configurations keep working unchanged – they are mapped to generic catalog entries and send exactly the same configuration to the board (tested). The ODrive + CAN workflow is the same as before. **New firmware:** DCLabRobot **0.4.0** (`..\Arduino Library - Updated v0.4.0`) adds RC servos (`LocalMotor::servo`, config `drv.type = "servo"`); boards on 0.3.x keep working for everything else, and the studio asks you to update before sending a servo joint.

**Not supported yet (shown, validated and drawn, but not sent):** BLDC driven from MCU pins (SimpleFOC Mini needs a FOC firmware path) and CAN steppers. **Add your own driver:** see [docs/ADDING_HARDWARE.md](docs/ADDING_HARDWARE.md) – it is one catalog entry.

Tests: `node tests/hw_arch.test.mjs` (migration, every path, catalog consistency, diagram safety rules) and `python tests/test_servo_sim.py` (servo on the simulated board).

---

# Version 7.3

## New in version 7.3: Robot Builder (`/#/builder`)

![Robot Builder](docs/v7.3_robot_builder.png)

Customise the robot like a game loadout. Start screen → **Robot Builder**, or *Open Robot Builder* in the Robot model panel, or `Start Robot Builder.bat`.

- **Templates**: 6-DOF arm, SCARA, Custom, Cartesian gantry, Cylindrical, Polar, Desktop 3-axis, Pan-tilt camera.
- **Build list** (left): Base → one slot per joint → End effector → Paint. Hover the gap between slots and press **+** to insert a part; drag a joint slot to reorder; ▲ ▼ duplicate delete on each slot.
- **Parts**: Revolute, **Continuous** (endless), Prismatic, **Fixed** (bracket / offset / tool mount, no motor) – and modules: spherical wrist, 2-axis wrist, universal joint, linear lift, XY gantry. Limits: 8 moving joints (library limit), 12 parts in total.
- **Customise** (right): joint type cards, d / a / α / θ sliders with 0 / ±90 / 180° snaps, range with quick presets, lead for linear axes, link style (plate / tube / T-slot beam), linear style (rail / telescopic / quill), housing colour and part size.
- **End effectors**: flange, parallel gripper, 3-finger gripper, vacuum cup, electromagnet, welding torch, spindle, pen, camera – tool length sets the **TCP**, grippers get a grip slider (and prismatic finger joints in Simulation 2.0 / URDF).
- **Base & mount**: pedestal, floor plate, riser, none; floor, **wall** or **ceiling** mount with height.
- **Paint**: housing / link / tool colours, metallic / matte / gloss, quick schemes.
- **Preview**: turntable, *Demo*, *Test part* (wiggles the selected joint or cycles the gripper), click a part in 3D to select its slot; stat bars (DOF, reach, horizontal reach, vertical range) show ▲ / ▼ after every change; undo / redo (Ctrl+Z / Ctrl+Y); Save / Load robot JSON.
- Every valid change is applied to the **Robot model** panel, **Simulation 2.0** (IK moves the TCP) and **Hardware control** (fixed joints get no motor).

| 9 end effectors | Wall and ceiling mounts |
|---|---|
| ![End effectors](docs/v7.3_end_effectors.png) | ![Mounts](docs/v7.3_wall_ceiling_mounts.png) |

**Model update:** a last rotary joint that carries the tool on its own axis (pan-tilt heads, wrist pitch with d = a = 0) is drawn as a U-yoke with the motor on the side, so the tool is no longer buried in the housing ([picture](docs/v7.3_pan_tilt_yoke.png)); housings got cable glands; the selection glow is subtler. **Move the robot in the builder:** switch the 3D view to **Move joints** and drag any part left / right (or up / down) to turn or slide its joint; or use the **Pose** sliders in the corner of the view, the **Move** slider and ±15° / ±10 mm buttons of the selected joint, and **Home**. **Camera** mode: left-drag rotate, right-drag / Shift-drag pan, wheel zoom, plus Iso / Front / Right / Top buttons. **View:** the turntable is off by default and switches itself off as soon as you drag or zoom the 3D view (the choice is remembered); less glide after releasing the mouse.

**Simulation 2.0 additions**
- **Collision check** (toolbar *Collisions*, on by default): self-collision between parts and with the floor, measured from the drawn CAD parts / URDF meshes as capsules. Touching parts turn red and the HUD names them with the overlap depth; every planned move and program is checked in advance (first collision time). Parts that already touch at the home pose count as designed contact. ([picture](docs/v7.3_sim2_collision.png))
- **Workspace** (toolbar): 3 000 sampled reachable tool points, coloured by height, with reach and z range.
- **Jog the tool** (IK tab): X / Y / Z steps and Rx / Ry / Rz turns in the world or tool frame, 1-50 mm / 1-15°, click for one step or hold to repeat.
- **Charts** tab: joint positions, joint speeds and tool speed of the last move, path length, peak speed, CSV export. ([picture](docs/v7.3_sim2_charts.png))
- **Program** tab: save / load programs as JSON.

**Hardware page:** every panel opens and closes (click its title); *Open all* / *Close all*; closed panels show a one-line summary and the state is remembered. ([picture](docs/v7.3_hardware_panels_closed.png))

**Fixed in 7.3:** prismatic joints of custom robots were drawn as shafts hanging to the floor – they are now a T-slot rail with a carriage, kept above the base ([picture](docs/v7.3_prismatic_rails.png)); extrusion beams were mirrored; template tools pointing the wrong way.

Reach and ranges in the stat bars are sampled from the joint limits (700 poses) – not a guaranteed workspace, and there is no payload / torque or self-collision check yet.

Tests: `node tests/builder.test.mjs`, `node tests/sim_tools.test.mjs` (collision, workspace, motion analysis) and `node tests/platform.test.mjs` (TCP identical in D-H, joint tree and exported URDF for every template, C/F joints, grippers and mounts).

---

# Version 7.2

## New in version 7.2: Robot Platform + Simulation 2.0

![Simulation 2.0](docs/sim2-workspace.png)

The robot model became a **platform** with the three layers you asked for, all in `frontend/js/platform/`:

```
Robot Platform  (frontend/js/platform)
│
├── Robot Model System   model/
│   ├── urdf.js            URDF Parser (+ exporter, own XML reader)
│   ├── mesh-loader.js     Mesh Loader: STL, OBJ, Collada (.dae), glTF / GLB
│   ├── hierarchy.js       Joint Hierarchy: tree, chains, tips, loop / root checks, mimic
│   └── description.js     RobotDescription (URDF structure, SI units) + bridge from the D-H model
│
├── Rendering Engine     render/
│   ├── geometry.js        Geometry: procedural CAD parts (housings, link plates, columns,
│   │                      pedestal, linear axis, gripper) + URDF primitives
│   ├── materials.js       Materials: physically based aluminium, anodizing, steel, cast iron, rubber
│   ├── lighting.js        Lighting: studio environment map + key / fill / rim lights
│   ├── shadows.js         Shadows: soft shadow map + shadow-catcher floor + grid
│   ├── camera.js          Camera: perspective / orthographic, Iso / Front / Right / Top, fit
│   ├── renderer.js        scene graph per link, CAD outline edges, picking, selection glow,
│   │                      frames, IK target gizmo, tool path, PNG export
│   └── cad-viewer.js      adapter: the Robot model panel uses the same engine
│
└── Simulation (2.0)     sim/
    ├── fk.js              Forward Kinematics on the joint tree (any URDF, branched, mimic)
    ├── ik.js              Inverse Kinematics: damped least squares, restarts, soft orientation
    ├── limits.js          Joint Limits: clamp, violations, near-limit warning
    └── trajectory.js      Motion Trajectory: synchronised joint moves, linear moves, programs
```

![Architecture v7.2](docs/architecture_v7_2.png)

**Why "Simulation 2.0" instead of merging the old simulator:** the v4 visualizer is one 1 900-line Python file with the web page inside a string and the robot geometry hard-coded per robot type. It cannot load a URDF, and splitting it into these layers would mean rewriting it (and you asked to keep it untouched). So it stays available as the *Classic simulator* (`/simulator`), and **Simulation 2.0** (`/#/sim2`) is the new, modular workspace. The Robot model panel *was* merged: its D-H model is now one input of the platform (a URDF is the other), and it draws with the new CAD renderer.

**CAD-style model** – generated from the D-H parameters, so editing a length reshapes the parts: cast pedestal with anchor bolts, chamfered motor housings with end caps and bolt circles, rotating output flanges, machined link plates with recessed covers, columns with collars, a linear-axis sleeve with a spline shaft (SCARA), an ISO flange with a parallel gripper. Physically based metals, studio reflections, soft shadows and dark outline edges; light and dark themes.

| 6-DOF arm (light theme) | SCARA | URDF demo with a program's tool path |
|---|---|---|
| ![6-DOF](docs/sim2-6dof-light.png) | ![SCARA](docs/sim2-scara.png) | ![URDF](docs/sim2-urdf-demo.png) |

**Simulation 2.0 page**
- **Robot**: from the Robot model panel (follows its D-H edits; *Mirror* shows its pose: manual, demo or live encoders, read-only), or **Import URDF** (pick the `.urdf` with its meshes, or the whole package folder), or the **Demo URDF** (4 axes + gripper: branched tree, mimic finger, STL meshes). **Export URDF** for ROS 2 and other tools.
- **Joints**: sliders and values within the limits, near-limit warning, Home / Move home.
- **IK**: target X Y Z, keep tool orientation, choose the end-effector link, **drag the orange target in 3D** (live IK), Solve / joint move / **linear move**; unreachable targets are reported with the remaining distance.
- **Program**: add poses, joint or linear moves, speed %, dwell, trapezoid or quintic profile, playback speed, loop, tool path.
- **View**: Iso / Front / Right / Top, perspective / orthographic, edges, shadows, frames, grid, PNG screenshot.
- It never sends commands to the real robot.

Run: `python dc_lab_studio.py --page sim2` or double-click `Start Simulation 2.0.bat`. Tests: `node tests/platform.test.mjs` (D-H ↔ joint tree frames identical, URDF parse / export round trip, IK, limits, trajectories).

---

# Version 7.1

## New in version 7.1: Calibration wizard (`/#/calibrate`, or **Calibrate** in Hardware control)

![Calibration wizard](docs/calibration-wizard.png)

Brings each joint from "wired up" to "moving correctly", with the fixes applied live and saved on the board at the end (no restart):

1. **Wiring** – turn the joint by hand: each encoder gets a tick when it sees the movement (and the wizard notices if the two encoders count opposite ways).
2. **Direction** – ESP32-driven motors get a short *open-loop* move; the wizard tells whether the motor, the motor encoder or the joint encoder is reversed and fixes it. ODrive joints make a small closed-loop move (the ODrive checks its own motor). Then a **check by eye** that "+" is the robot model's positive direction.
3. **Gear ratio** – measured from motor side vs joint encoder during a ±15° back-and-forth (backlash measured too), or with a protractor when there is no joint encoder.
4. **Zero & limits** – absolute joint encoder (AS5047/AS5600): a permanent zero. Otherwise a **power-on pose** (the angle the joint is at when the board starts). Mark both ends of the travel and apply limits with a margin.
5. **First tuning** – careful automatic step tests that raise or lower kp / pos_gain until the response is fast with little overshoot.
6. **Save** – everything (gear, directions, zero, limits, power-on pose, gains) stored on the board; sketch-configured boards get **Copy as sketch code**. Hardware control and the Robot model mark the joint "✓ calibrated".

Needs **DCLabRobot 0.3.1** (`..\Arduino Library - Updated v0.3.1`). Try it without hardware on a simulated robot with deliberate wiring mistakes (reversed stepper + wrong belt ratio, reversed joint encoder, reversed DC motor encoder):

```powershell
cd "C:\Users\Phack sokunnasa\Downloads\robot_visualizer\version 7.3"
python tools/simulated_board.py --calibrate --miswired
```
or double-click `Start Calibration wizard (simulated, miswired).bat`.

New files: `frontend/js/views/calibration-wizard.js`, `frontend/js/calibration.js`, `tests/calibration.test.mjs`, `tests/test_calibration.py`.
Tests: add `python tests/test_calibration.py` and `node tests/calibration.test.mjs` to the list below.

---

# Version 7

## New in version 7

![Motor lab: encoder compare, readouts and backlash measurement](docs/motor-lab.png)

**1. Motor lab (`/#/lab`, or the "Motor lab" button in Hardware control)**
- **Live encoder graphs** from the board's own clock: *Position* (target vs actual), *Encoder compare*, *Velocity*, *Error & output* (PID output on a second axis). Window 2–60 s, Pause, **Record** (all joints → CSV), **CSV** of the visible window.
- **Motor encoder vs joint encoder:** both drawn as an angle at the joint, plus Δ = motor side − joint encoder, an XY plot (a perfect drive train is the 45° line, backlash makes a loop) and live numbers: mean offset, RMS / max Δ, **backlash** (Δ jump at direction reversals), **drift** (slip or missed steps), **gear-ratio check** (Δ growing with the angle → suggested ratio) and tracking error.
- **Move:** Go to an angle, jog buttons, and **test patterns** (back-and-forth, sine, triangle) for backlash and tracking tests.
- **Advanced → PID tuning:** reads the live gains (ESP32 PID `kp ki kd kff imax omax`, or ODrive `pos_gain vel_gain vel_int_gain`), **Apply** (RAM) / **Apply & save** (flash) / **Copy as code**.
- **Advanced → Step-response test:** the board steps the target without a motion profile; the studio measures rise time, overshoot, settling time, steady-state error and IAE, gives tuning hints and overlays the last runs with their gains so you can compare.
- The telemetry rate is set automatically from the baud rate (100 Hz needs `robot.begin(921600)`).

**2. Hardware without CAN** – motor driver choices are now *ODrive (CAN)*, *Stepper Step/Dir (ESP32 pins)*, *DC motor + H-bridge (ESP32 pins)* or *None*. For ESP32-driven motors a second row under the joint sets the driver pins (STEP/DIR/EN or PWM/DIR/EN or IN1/IN2, PWM Hz), the **motor encoder** (quadrature / AS5047 / AS5600) that closes the PID loop, which encoder the PID follows (motor or joint), the PID gains and speed/acceleration/following-error limits. Pin checks, "Send to board" and "Generate Arduino sketch" cover all of it.

![Hardware control with a stepper and a DC motor driven from ESP32 pins](docs/hardware-control-local.png)

**3. Arduino library DCLabRobot 0.3.0** (`firmware/DCLabRobot`, protocol 2, backwards compatible): `LocalMotor` (Step/Dir and DC, 1 kHz PID, trapezoid profile, following-error fault), dual encoders per joint, live gains (`GET_GAINS`/`SET_GAINS`), extended telemetry. New examples `06_StepperClosedLoop`, `07_DCMotorPID`. The update package with changelog and install steps is in `..\Arduino Library - Updated v0.3.0`.

### Run v7

```powershell
cd "C:\Users\Phack sokunnasa\Downloads\robot_visualizer\version 7.3"
python dc_lab_studio.py                     # real hardware: http://localhost:8000
python tools/simulated_board.py --lab       # no hardware: simulated board, opens the Motor lab
```
Or double-click `Start Studio.bat`, `Start Studio (simulated board).bat` or `Start Motor lab (simulated board).bat`.

The simulated board has: Base Yaw = stepper on ESP32 pins with AS5047 motor encoder + AS5600 joint encoder (5:1 gearbox with 0.69° backlash), Shoulder = ODrive + quadrature joint encoder, Elbow = DC motor with motor encoder, three more ODrive joints.

### Tests
```powershell
python tests/test_motor_lab.py; python tests/test_robot_link.py; python tests/test_server_ws.py
node tests/hw_catalog.test.mjs; node tests/lab_analysis.test.mjs; node tests/kinematics.test.mjs
```

New files: `frontend/js/views/motor-lab.js`, `frontend/js/chart.js`, `frontend/js/lab-analysis.js`, `backend/analysis/step_response.py`, `tests/test_motor_lab.py`, `tests/lab_analysis.test.mjs`, firmware `DCLabActuator.h`, `DCLabPid.*`, `DCLabLocalMotor.*`.

---

# Earlier versions (still part of v7)


Start screen and workspace selection for the modular robotics platform.
The robot visualizer (`simulation/robot_visualizer_4.py`) is an unchanged copy of v4.

## Run

```powershell
cd "C:\Users\Phack sokunnasa\Downloads\robot_visualizer\version 7.3"
pip install -r requirements.txt     # once: aiohttp + pyserial
python dc_lab_studio.py             # opens http://localhost:8000
```

Options: `--port 8080`, `--no-browser`. Stop with Ctrl+C.
If port 8000 is busy the studio uses the next free port and prints it.

## Workflows

| Screen | URL | Needs hardware |
|---|---|---|
| Start screen | `/` | No |
| Simulator (v4 visualizer, unchanged file + "Studio" back button added when served) | `/simulator?robot=articulated` or `scara` | No |
| Hardware connection | `/#/hardware` | Optional |

The serial connection is owned by the Python backend, so it stays open while you move
between the start screen and the simulator. The chosen robot model is shared by both
workflows — connecting hardware never rebuilds the model.

## Architecture

```
Browser (frontend/)  ──WebSocket /ws──►  Python backend (backend/)  ──USB Serial──►  any controller
   start + hardware views                 server.py   (aiohttp, one port)          ESP32 / STM32 / Arduino /
   simulator page (unchanged) ─HTTP─►     sim_bridge  (/simulator, /api/ik, /api/fk)  RP2040 / custom
                                          devices/    (discovery, manager, transports)
```

- `backend/ws_protocol.py` — message format `{type, id, payload}` and the list of message types.
- `backend/devices/transports/base.py` — Transport interface; `serial_transport.py` implements USB Serial.
  Network/other links plug in here later without frontend changes.
- `backend/devices/board_hints.py` — USB VID/PID → display hint only. Nothing branches on the board type.
- `backend/devices/manager.py` — connection state machine: disconnected → connecting → connected / error.

### WebSocket messages

| Browser → backend | Backend → browser |
|---|---|
| `hello` | `server.info` (version, capabilities, robots) |
| `session.get`, `session.set {robot_type}` | `session.state` |
| `ports.list` | `ports.result`, `ports.changed` (plug/unplug) |
| `device.connect {transport, port, baud}`, `device.disconnect`, `device.get` | `device.state`, `device.log` (raw text lines) |
| `ping` | `pong`, `error {code, message}` |

| `robot.get`, `robot.command {cmd, joint?, value?}`, `robot.config.get/apply/clear`, `robot.scan`, `robot.telemetry_rate {hz}` | `robot.state`, `robot.telemetry`, `robot.fault`, `robot.reply` |

## Hardware control (DCLabRobot boards)

```
Laptop --USB-C--> ESP32 (DCLabRobot library) --CAN--> MKS ODrive Mini A (ID 0) --> MKS ODrive Mini B (ID 1)
                        |-- encoders: AB quadrature / AS5047 (SPI) / AS5600 (I2C)
```

- `firmware/DCLabRobot/`: the Arduino library (see its README). You can also download it from the website as a .zip.
- `frontend/js/views/hardware-control.js` and `frontend/js/hw-catalog.js`: let you choose the microcontroller, link, transceiver, pins, motor driver, CAN ID and encoder for each joint, check the pins, send the configuration to the board or generate the sketch, and show live joints with Enable/Move/STOP (Esc).
- `backend/devices/dclab_protocol.py`: `{json}*CRC16` line frames. `backend/devices/robot_link.py`: handshake, requests/ACK, telemetry, faults, and a 200 ms heartbeat for the board's 500 ms watchdog.
- Tests: `python tests/test_robot_link.py`, `python tests/test_server_ws.py` (needs aiohttp), `node tests/hw_catalog.test.mjs`.

## New in version 6: Robot model panel (beside Hardware control)

![Robot model, 6-DOF arm following the encoders](docs/robot-model-6dof.png)

- **Robot type:** choose a 6-DOF arm, a SCARA or a custom robot. Set the arm lengths, and add or remove joints, either revolute (R) or prismatic (P), up to 8.
- **D-H parameters:** every joint is a row of θ, d, a, α plus its range. The joint variable is outlined: θ for R joints, d for P joints. A collapsible section explains the convention, the matrix A_i and T_0^n = A_1…A_n.
- **Simplified 3D robot (Three.js):** each link is drawn as its two D-H segments, d along z(i-1) and then a along x(i). The frames {0}…{n} are drawn too (x red, y green, z blue).
- **Kinematic diagram (SVG):** shows the live pose in side, front or top view, using standard symbols. A revolute joint whose axis points at you is a circle with a dot; one whose axis lies in the plane is a cylinder seen from the side; a prismatic joint is a sleeve. The base is drawn as hatched ground and the tool as a gripper.
- **End effector:** position (x, y, z), roll/pitch/yaw and the full T_0^n matrix, updated live.
- **Joint selection is shared:** clicking a joint row in Hardware control, a joint in the 3D view or a joint in the diagram highlights it everywhere. The joint glows orange with a pulsing ring and plays a short wiggle. Newly added joints pop in.
- **Modes:**
  - **Manual:** move the joints with sliders.
  - **Follow encoders:** the model moves with the board's live joint values. A prismatic joint converts the board value with its lead (mm per turn).
  - **Demo:** every joint sweeps through its range.
- Joint *i* in the model is joint *i* in Hardware control. **Use in Hardware control** copies the model's joint names and count across. Every joint shows its hardware link (CAN ID, encoder, online status).

### Try it without hardware

```powershell
python tools/simulated_board.py        # studio + a simulated DCLabRobot board
```

The simulated board speaks the real protocol. While its joints are disabled, it pretends someone moves the robot by hand. `/?mode=follow#/hardware` opens the model in Follow encoders mode.

New files: `frontend/js/kinematics.js` (D-H math and presets), `frontend/js/robot-viewer3d.js`, `frontend/js/kinematic-diagram.js`, `frontend/js/joint-bus.js`, `frontend/js/views/robot-model.js`, `tools/simulated_board.py` and `tests/kinematics.test.mjs`.
