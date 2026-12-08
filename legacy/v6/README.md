# DC_LAB Robotic Studio — version 6

Start screen and workspace selection for the modular robotics platform.
The robot visualizer (`simulation/robot_visualizer_4.py`) is an unchanged copy of v4.

## Run

```powershell
cd legacy/v6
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
