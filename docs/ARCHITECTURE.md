# 🏗️ Architecture

> Status: **design**. It describes the target system. Since Phase 1.5 the
> code has this layout and is generic: every robot, the two v4 robots
> included, comes from its file in `robots/`, with kinematics in Python
> behind `WS /ws`. The backend side of hardware communication (Phase 2) is
> built and tested against FakeDevice, and so is the connect UI (wizard, STOP,
> fault banner, status bar). Motion on hardware and the firmware library came in Phase 3; Phase 4 added
> TCP, ports for more boards (built, not flashed), capability checks and the conformance tool. Each module below is marked
> with its status.

## 1. Layers

```mermaid
flowchart TB
    subgraph FE ["🖥️ Browser · frontend/ · Vite + TypeScript + Three.js"]
        V["3D viewer"] --- UI["Panels: joints · IK target · paths<br/>hardware wizard · telemetry graphs"]
    end
    subgraph BE ["🐍 Python backend · backend/ · FastAPI"]
        API["api/ · REST + WebSocket"] --> SES["session/ · RobotSession per client"]
        SES --> MOD["model/ · robot description"]
        SES --> KIN["kinematics/ · FK · Jacobian · IK"]
        SES --> COL["collision/"]
        SES --> JS["joints/ · SimulatedJoints | HardwareJoints"]
        JS --> HW["hardware/ · transports · protocol · devices · mapping"]
    end
    subgraph FW ["🔌 Firmware · firmware/ · C++ / PlatformIO"]
        PH["protocol handler"] --> CH["channels: motor + encoder + PID"]
        SAFE["limits · watchdog · fault latch · safe stop"] -.-> CH
    end
    R[("📄 robots/*.yaml")] --> MOD
    FE <-->|"HTTP + WebSocket /ws"| API
    HW <-->|"device protocol over USB serial · TCP · CAN"| PH
```

| Layer | Does | Never does |
|---|---|---|
| Browser | Draws, takes input, shows graphs | Kinematics, control loops, hardware-specific logic |
| Backend | Kinematics, sessions, safety checks, device connections | Real-time feedback loops |
| Firmware | PID, encoders, limits, watchdog, safe stop | Robot geometry |

**The robot description** (`robots/*.yaml`) is read by the backend, which
serves the parsed version to the frontend. It is the one shared definition of
the robot's structure.

## 2. Repository layout (target)

```
Robotic_Simulator/
├── backend/                     Python package `robotic_simulator`
│   ├── pyproject.toml
│   ├── src/robotic_simulator/
│   │   ├── math3d.py            Transform, rotations (numpy-backed)
│   │   ├── model/               description schema, loader, unit parsing
│   │   ├── kinematics/          fk.py, jacobian.py, ik.py, ik_dls.py, workspace.py, plugins/scara_analytic.py
│   │   ├── collision/           shapes.py, checker.py (self + floor contacts), path.py (Phase 4)
│   │   ├── conformance/         the device checks and `robotic-simulator conformance` (Phase 4)
│   │   ├── joints/              source.py, simulated.py, hardware.py
│   │   ├── hardware/            transports/, protocol/, devices/, discovery.py, manager.py; mapping.py, profiles/ (Phase 3)
│   │   ├── session/
│   │   ├── api/                 app.py, ws.py, schemas.py
│   │   ├── cli.py               `robotic-simulator` command
│   │   └── web/                 built frontend (copied at release)
│   └── tests/
├── frontend/                    Vite + TypeScript
│   ├── src/
│   │   ├── app/                 app state, main loop, auto paths
│   │   ├── viewer/              scene, robot builder from description, materials
│   │   ├── robots/              helpers for the served robot model (types in api/messages.ts)
│   │   ├── ui/                  panels, sliders, HUD, theme
│   │   ├── api/                 WebSocket client, typed messages
│   │   ├── collision/           visual interference highlight (display only)
│   │   └── selftest/
│   └── tests/
├── firmware/                    PlatformIO project: lib/RoboSimDevice, native_device, esp32_placeholder (Phase 3); STM32, RP2040, Mega ports (Phase 4)
├── robots/                      robot description files (YAML)
├── tools/                       baseline, fixture, GLB and protocol-vector generators (URDF import/export lives in model/)
├── legacy/v4/                   frozen prototype and regression baselines
└── docs/
```

## 3. Modules

For each module: owner directory, inputs and outputs, dependencies, how it is
tested, and whether it affects the device protocol or the hardware
abstraction.

| Module | Owns | Inputs → Outputs | Depends on | Tested by | Protocol / HAL impact | Status |
|---|---|---|---|---|---|---|
| `model` | Robot description schema and loader | YAML file → validated `RobotModel` tree | `math3d` | Schema tests, unit parsing, error messages for bad files | Holds the `hardware` mapping block | ✅ Phase 1.5 Step 2 |
| `kinematics.fk`, `kinematics.jacobian` | Forward kinematics and the geometric Jacobian | `RobotModel`, joint vector → `FkResult` (transform per link and per end effector, world frame per moving joint); + end-effector name → 6×n Jacobian | `model`, numpy | Equal to the v4 FK on 1,000 random poses; reference tree walk; branched test robot; Jacobian vs finite differences | None | ✅ Phase 1.5 Steps 3–4; used by `WS /ws` (Step 5) |
| `kinematics.ik` | IK: `solve_ik`, the solver registry, workspace projection, the `dls` solver and the `scara_analytic` plugin | model, target, seed (+ end effector, optional rpy) → `IKResult` | `fk`, `jacobian`, `model`, numpy | v4 path baselines; every v4 SCARA IK step; IK→FK round trip on 1,000 random targets per robot | None | ✅ Phase 1.5 Step 4; used by `WS /ws` (Step 5) |
| `collision` | Self and floor checks (environment later) | model, link frames → contact pairs | `model`, `fk` | v4 interference sweep baseline | Gates hardware commands | ✅ backend check (P2-T7), in every `state` as `state.collision` (P2-T6); ✅ colliding hardware targets refused (P3-T8); ✅ colliding straight paths refused (`collision/path.py`, P4-T3) |
| `joints` | `JointStateSource` interface and implementations | commands → `JointState` stream | `model`; `hardware` for `HardwareJoints` | Simulated timing tests; hardware tests via `FakeDevice` | Defines what hardware must provide | ✅ `JointStateSource`, `SimulatedJoints` (Step 5); ✅ `HardwareJoints` (P3-T7) |
| `session` | Per-client robot state, mode, active source | API messages → state updates | `model`, `kinematics`, `joints` | Multi-client tests | None | ✅ `RobotSession` per WebSocket (Step 5); `session/hardware.py` routes `hw.*` to the DeviceManager (P2-T6), and the tuning and analysis requests (`session/tuning.py` shapes the results, P5-T6) |
| `api` | REST + WebSocket server | network messages ↔ session calls | `session`, FastAPI | API contract tests | None | ✅ `GET /api/robots[/{name}]` (Step 2) and `WS /ws` (Step 5); the v4 REST endpoints are gone (final integration); `hw.*` ✅ (P2-T6), with motion `hw.enable`/`disable`/`speed`/`jog`/`set_zero` ✅ (P3-T8); `path.*` 📋 |
| `hardware.transports` | Byte streams: serial, pseudo-terminal, loopback, TCP | bytes ↔ bytes | pyserial, pyserial-asyncio-fast, asyncio | Loopback, pty and TCP tests | Transport only | ✅ Phase 2 (P2-T2); ✅ TCP (P4-T1, [ADR-0010](adr/0010-tcp-transport.md)) |
| `conformance` | The device checks (levels `protocol` and `motion`) and the `robotic-simulator conformance` command | a device connection → per-check results, a JSON report | `hardware.devices`, transports | Every check against FakeDevice and `native_device`, over pty and TCP | Tests the protocol | ✅ P4-T10 ([CONFORMANCE.md](CONFORMANCE.md)) |
| `hardware.discovery` | Serial port list + display-only board hint | — → ports | pyserial | Unit tests | None | ✅ Phase 2 (P2-T2) |
| `hardware.protocol` | Framing, CRC, versioning, codec | bytes ↔ typed messages | — | Codec fuzz tests | **Defines the protocol** | ✅ Phase 2 (P2-T1; multi-line CAPABILITIES, ADR-0009) |
| `hardware.devices` | `DeviceClient`: handshake, requests, ACKs, telemetry, `FakeDevice` | messages ↔ device state | protocol, transports | Against `FakeDevice` | Uses the protocol | ✅ Phase 2 (FakeDevice P2-T3, incl. `--pty`; DeviceClient P2-T4) |
| `hardware.manager` | `DeviceManager`: connected devices, one controller per device, STOP from any session, event fan-out | connect specs, session calls ↔ device events | `hardware.devices` | Against `FakeDevice` | None | ✅ Phase 2 (P2-T5) |
| `hardware.mapping` | Joint ↔ channel conversion (gear ratio, offset, direction) | joint units ↔ actuator units | `model` | Unit tests | **Defines the HAL boundary** | ✅ `mapping.py`, hardware profiles (P3-T6) |
| `frontend.viewer` | Scene, robot meshes from the description, Y-up root | parsed description, joint state → pixels | three | Visual self-test, Playwright | None | ✅ every robot built from its description (Step 3); Z-up world group for target and trail |
| `frontend.ui` | Panels, sliders, modes, hardware panel | user input → API messages | `api` client | Vitest, Playwright | None | 🟡 v4 UI on `WS /ws`, generic over joints, units and paths (Phase 1.5); hardware shell ✅ (Phase 2: connect wizard, `Simulate | Hardware` switch, STOP + `Space`, fault banner, status bar; `app/hardware.ts` keeps the state) |
| `firmware` | Real-time control on the MCU | protocol messages ↔ motor and encoder I/O | board SDK | Unit tests (native), hardware-in-loop | **Implements the protocol** | ✅ library + PC build (P3-T1…T4), PC TCP transport (P4-T4); 🟡 ESP32 (placeholder board, USB and Wi-Fi), STM32 Nucleo-F446RE, Raspberry Pi Pico and Arduino Mega 2560 build in CI, bench tests pending (P3-T5, P4-T4…T7) |

## 4. Key data flows

### 4.1 Simulation, manual joint slider
```
slider (deg) ─ui→ ws {type:"joints.command", q:[rad…]}
  → session → SimulatedJoints.command(q) → JointState
  → ws {type:"state", q, qd, q_cmd, ee} (60 Hz while moving) → viewer sets joint transforms
```
The viewer applies joint values to its scene graph, so drawing isn't a second
FK engine. The self-test checks that drawn TCP positions match the backend FK.

### 4.2 Simulation, IK target
```
drag target ─ui→ ws {type:"ik.solve", ee:"tool", target:{xyz, rpy?}}
  → session → kinematics.ik.solve_ik(model, target, seed=last commanded q)
  → IKResult{q, error, clamped} → ws ik.result; SimulatedJoints.command(q) → state → viewer
```

### 4.3 Hardware, command and feedback (✅ Phase 3, tested against FakeDevice)
```
ui ─ws→ joints.command(q)
  → session → safety checks (limits, collision, velocity) → HardwareJoints.command(q)
  → mapping: joint → channel units → DeviceClient.SET_POSITION(ch, pos)
  ⇄ device (firmware PID loop at kHz rate)
  ← TELEMETRY(ch, pos, vel, faults) at 50–200 Hz
  → mapping: channel → joint units → JointState → session → ws state → viewer
```
In hardware mode the viewer shows **measured** positions, and the commanded
pose (`state.q_cmd`) as a translucent ghost while the motors are enabled.

## 5. Sessions and state

- One `RobotSession` per WebSocket connection. It holds the loaded model,
  mode, current joint state and the active `JointStateSource`.
- Kinematics and collision are **pure functions**. Unlike v4's global
  engines, they hold no state.
- A **hardware device belongs to at most one session at a time**. Other
  sessions may observe it and press STOP, nothing else (SAFETY.md rule 10).
  This prevents two tabs from fighting over a real motor.

## 6. Frames and units

Right-handed, **Z-up**, SI units (m, rad, s) everywhere in code and on the
wire. See [ADR-0002](adr/0002-frames-and-units.md). Conversions happen in
exactly three places:

1. **The robot file loader:** `"90deg"`, `"150mm"` → SI.
2. **The UI display:** SI → degrees and mm for people.
3. **The viewer root:** one `rotation.x = -π/2` maps Z-up to Three.js Y-up.

## 7. Extension points

| To add… | You write… | You don't touch… |
|---|---|---|
| A new robot | `robots/<name>.yaml` | any code |
| A special IK solver | `kinematics/plugins/<name>.py`, registered by name | other solvers |
| A new transport (CAN, RS-485) | `hardware/transports/<name>.py` | protocol, devices |
| A new board | a firmware port implementing the board HAL | backend, frontend |
| A new motor or encoder type | firmware driver classes | backend (it sees capabilities only) |
| An analysis tool | a frontend panel that consumes `telemetry` | control code |

## 8. Decision records

| ADR | Decision | Status |
|---|---|---|
| [0001](adr/0001-kinematics-in-python-backend.md) | Kinematics runs in the Python backend | Accepted |
| [0002](adr/0002-frames-and-units.md) | Z-up, right-handed, SI units internally | Accepted |
| [0003](adr/0003-robot-description-format.md) | URDF-like YAML robot description | Accepted |
| [0004](adr/0004-frontend-vite-typescript.md) | Frontend uses Vite + TypeScript, Three.js via npm | Accepted |
| [0005](adr/0005-backend-fastapi-websocket.md) | Backend uses FastAPI + WebSocket | Accepted |
| [0006](adr/0006-real-time-control-on-microcontroller.md) | Real-time control only on the microcontroller | Accepted |
| [0007](adr/0007-device-protocol-v0-framing.md) | Device protocol v0: JSON lines with CRC | Accepted |
| [0008](adr/0008-serial-io-asyncio.md) | Serial I/O on asyncio (pyserial-asyncio-fast) | Accepted |
| [0009](adr/0009-capabilities-across-lines.md) | CAPABILITIES larger than one protocol line | Accepted |
