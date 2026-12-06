# 🔌 Browser ↔ Backend API

> Status: 📋 **draft**, except the two `GET /api/robots` endpoints (✅ Phase 1.5
> Step 2). Today the FastAPI backend also serves the v4 REST endpoints,
> unchanged: `GET /api/config`, `POST /api/ik`, `POST /api/fk`, and
> `POST /api/report` for the self-test (types in `frontend/src/api/messages.ts`).
> The WebSocket API below replaces those in Phase 1.5 Step 5 (simulation
> messages) and Phase 2 (hardware messages).
> Server stack: [ADR-0005](adr/0005-backend-fastapi-websocket.md).

The backend listens on **`127.0.0.1:8000`** (localhost only).

| Channel | Used for |
|---|---|
| `GET /` | The built frontend |
| `GET /api/robots` | ✅ List robot files: `[{name, title, description, joints, problems}]`. `joints` is the number of moving joints; a file that fails to load has `joints: null` and its error messages in `problems` |
| `GET /api/robots/{name}` | ✅ One loaded, SI-normalized robot model ([format](ROBOT_DESCRIPTION.md#10-loaded-model-served-to-the-frontend)). `404 {detail, available}` for an unknown name, `422 {detail, problems}` for a file with errors |
| `GET /api/health` | `{ok, version, protocol_versions}` |
| `WS /ws` | Everything live: commands, state, hardware, telemetry |

---

## 1. Message envelope

Every WebSocket message is one JSON object:

```json
{ "v": 1, "type": "ik.solve", "id": "c-42", ...payload }
```

| Field | Meaning |
|---|---|
| `v` | API version (integer). The server rejects unknown major versions. |
| `type` | `namespace.action`, e.g. `joints.command` |
| `id` | Optional. Set it on requests that expect a reply. The reply has `re: "<id>"`. |

**Units are SI** (m, rad, s). Joint arrays follow the model's `joint_order`.

**Errors** come back as:

```json
{ "v": 1, "type": "error", "re": "c-42", "code": "IK_UNREACHABLE", "message": "Target is 0.12 m outside reach", "hint": "Move the target closer to the base" }
```

## 2. Session

```mermaid
sequenceDiagram
    participant UI as Browser
    participant BE as Backend
    UI->>BE: session.hello {client:"web", version}
    BE-->>UI: session.welcome {session_id, api_versions}
    UI->>BE: session.load_robot {name:"mini_scara"}
    BE-->>UI: session.robot_loaded {name, joint_order, home}
    BE-->>UI: state {q, tcp, ...}  (on every change)
```

| Type (client → server) | Payload | Reply |
|---|---|---|
| `session.hello` | `{client, version}` | `session.welcome` |
| `session.load_robot` | `{name}` | `session.robot_loaded` |
| `session.set_mode` | `{mode: "simulation" \| "hardware"}` | `session.mode` |

## 3. Simulation and kinematics

| Type | Payload | Reply / effect |
|---|---|---|
| `joints.command` | `{q: [..]}` | Clamped to limits, then pushed as a `state` message |
| `joints.home` | `{}` | Goes to the home pose; `state` |
| `ik.solve` | `{ee: "tool", target: {xyz: [x,y,z], rpy?: [r,p,y]}, apply: true}` | `ik.result`; plus a `state` message if `apply` |
| `fk.compute` | `{q: [..]}` | `fk.result {links: {name: [16 floats]}, ee: {...}}` (doesn't move the robot) |
| `path.play` | `{kind: "circle" \| "box" \| "lissajous", ee, speed}` | Streams `state`; `path.done` |
| `path.stop` | `{}` | — |

```json
{ "v":1, "type":"ik.result", "re":"c-7",
  "ok": true, "q": [0.41, -1.02, 0.15],
  "requested": [0.30, 0.20, 0.30], "target": [0.30, 0.20, 0.30],
  "clamped": false, "error_m": 0.00002, "tilt_rad": 0.0, "solver": "dls", "ms": 2.1 }
```

## 4. State stream (server → client)

Sent whenever the joint state changes. In hardware mode it's sent at the
telemetry rate, throttled to 60 Hz for the UI.

```json
{ "v":1, "type":"state", "t": 12.345,
  "mode": "simulation", "source": "simulated",
  "q": [0.41, -1.02, 0.15], "qd": [0, 0, 0],
  "q_cmd": [0.41, -1.02, 0.15],
  "ee": { "tool": [0.30, 0.20, 0.30] },
  "collision": { "ok": true, "pairs": [] } }
```

The viewer applies `q` to its scene graph. In hardware mode `q` is
**measured** and `q_cmd` is **commanded** (drawn as the ghost robot).

## 5. Hardware (📋 Phase 2–3)

```mermaid
sequenceDiagram
    participant UI as Browser
    participant BE as Backend
    participant D as Device
    UI->>BE: hw.ports.list
    BE-->>UI: hw.ports [{port:"/dev/ttyUSB0", description:"CP2102", vid_pid}]
    UI->>BE: hw.connect {transport:"serial", port, baud:921600}
    BE->>D: HELLO
    D-->>BE: HELLO_ACK {device, fw, protocol, channels}
    BE->>D: GET_CAPABILITIES
    D-->>BE: CAPABILITIES {...}
    BE-->>UI: hw.device {id, info, capabilities, status:"connected"}
    UI->>BE: hw.map {joint:"q1", device, channel:0, gear_ratio, ...}
    UI->>BE: hw.enable {}
    BE->>D: CONFIGURE_JOINT ×n, ENABLE
    D-->>BE: TELEMETRY (50–200 Hz)
    BE-->>UI: state {q measured} + hw.telemetry
```

| Type | Payload | Notes |
|---|---|---|
| `hw.ports.list` | `{}` | → `hw.ports` |
| `hw.connect` | `{transport: "serial" \| "tcp" \| "fake", port?, baud?, host?}` | → `hw.device` or `error` |
| `hw.disconnect` | `{device}` | The device is told to stop first |
| `hw.map` | `{joint, device, channel, gear_ratio, direction, zero_offset}` | Stored in the hardware profile |
| `hw.enable` / `hw.disable` | `{}` | Enable refuses while faults or unmapped joints exist |
| `hw.stop` | `{}` | **Safe stop.** Highest priority, never queued behind other messages |
| `hw.clear_fault` | `{device, channel?}` | |
| `hw.jog` | `{joint, delta}` | Small test moves in the connect wizard |
| `hw.telemetry` (s→c) | `{device, t, channels: [{pos, vel, cur?, err?, pid_out?}]}` | Advanced graphs |
| `hw.fault` (s→c) | `{device, channel?, code, message}` | Shown as the fault banner |
| `hw.status` (s→c) | `{device, link: "ok" \| "degraded" \| "lost", rtt_ms}` | Status bar |

## 6. Error codes

| Code | When |
|---|---|
| `BAD_MESSAGE` | Invalid JSON, unknown type, or wrong field types |
| `UNSUPPORTED_VERSION` | Unknown `v` |
| `NO_ROBOT` | A command arrived before `session.load_robot` |
| `ROBOT_NOT_FOUND` / `ROBOT_INVALID` | Missing or invalid file (`details` lists the problems) |
| `IK_UNREACHABLE` | No solution within tolerance; the closest pose is in `ik.result` |
| `LIMIT_VIOLATION` | A command is outside the joint limits (clamped in sim, rejected in hw) |
| `COLLISION` | A hardware command would collide; rejected |
| `HW_NOT_CONNECTED` / `HW_BUSY` | No device, or another session owns it |
| `HW_FAULT` | The device reported a fault; clear it first |
| `HW_TIMEOUT` | The device didn't acknowledge in time |

## 7. Types in code

- **Backend:** pydantic models in `backend/src/robotic_simulator/api/schemas.py`.
- **Frontend:** `frontend/src/api/messages.ts`, a discriminated union on `type`.
- A contract test sends one example of every message type through both.
