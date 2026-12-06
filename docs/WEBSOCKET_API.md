# 🔌 Browser ↔ Backend API

> Status: ✅ `GET /api/robots` (Phase 1.5 Step 2) and ✅ `WS /ws` with the
> session, simulation, kinematics and state messages of §1–4 (Phase 1.5
> Step 5), except `path.*` (📋: the browser plays the robot file's
> `display.paths` with `ik.solve`). Hardware (§5): 🟡 Phase 2 has ports,
> connect, mapping, STOP, faults, link status and telemetry; enabling and
> motion are 📋 Phase 3 and answer `NOT_AVAILABLE`.
> The app uses only these. The v4 REST endpoints (`GET /api/config`,
> `POST /api/ik`, `POST /api/fk`) were removed in the Phase 1.5 final
> integration; `POST /api/report` stays for the browser self-test. Types:
> `frontend/src/api/messages.ts`.
> Server stack: [ADR-0005](adr/0005-backend-fastapi-websocket.md).

The backend listens on **`127.0.0.1:8000`** (localhost only).

| Channel | Used for |
|---|---|
| `GET /` | The built frontend |
| `GET /api/robots` | ✅ List robot files: `[{name, title, description, joints, problems}]`. `joints` is the number of moving joints; a file that fails to load has `joints: null` and its error messages in `problems` |
| `GET /api/robots/{name}` | ✅ One loaded, SI-normalized robot model ([format](ROBOT_DESCRIPTION.md#10-loaded-model-served-to-the-frontend)). `404 {detail, available}` for an unknown name, `422 {detail, problems}` for a file with errors |
| `GET /api/health` | 📋 `{ok, version, protocol_versions}` |
| `WS /ws` | ✅ Everything live: commands, state, hardware and telemetry |

---

## 1. Message envelope

Every WebSocket message is one JSON object:

```json
{ "v": 1, "type": "ik.solve", "id": "c-42", ...payload }
```

| Field | Meaning |
|---|---|
| `v` | API version (integer, currently `1`). Any other value, or none, gets `UNSUPPORTED_VERSION`. |
| `type` | `namespace.action`, e.g. `joints.command` |
| `id` | Optional, 1–64 characters. Set it on requests that expect a reply. The reply (or `error`) has `re: "<id>"`. |

**Units are SI** (m, rad, s). Joint arrays follow the model's `joint_order`.

**Validation.** Every message is checked against its schema. Unknown fields,
wrong types, NaN and infinity are refused with a `BAD_MESSAGE` error whose
`details` name the fields; the connection stays open.

**Errors** come back as:

```json
{ "v": 1, "type": "error", "re": "c-42", "code": "ROBOT_NOT_FOUND",
  "message": "no robot named 'scra' (did you mean 'scara'?)",
  "hint": "Robot files live in robots/<name>.yaml",
  "details": ["articulated", "scara", "two_link_arm"] }
```

`hint` and `details` are optional.

## 2. Session

```mermaid
sequenceDiagram
    participant UI as Browser
    participant BE as Backend
    UI->>BE: session.hello {client:"web", version}
    BE-->>UI: session.welcome {session_id, api_versions}
    UI->>BE: session.load_robot {name:"mini_scara"}
    BE-->>UI: session.robot_loaded {name, joint_order, home, end_effectors}
    BE-->>UI: state {q, ee, ...}  (on every change)
```

**One session per connection.** Each WebSocket gets its own `RobotSession`
(model, mode, joint state). Two browser tabs never affect each other. A
reconnect starts a new session: the client loads its robot again, and
commands sent before the drop are not replayed (`frontend/src/api/ws.ts`).

| Type (client → server) | Payload | Reply |
|---|---|---|
| `session.hello` | `{client, version}` | `session.welcome {session_id, api_versions}`. Optional: other messages work without it |
| `session.load_robot` | `{name}` | `session.robot_loaded {name, joint_order, home, end_effectors}`, then a `state` at home. The file is re-read on every load |
| `session.set_mode` | `{mode: "simulation" \| "hardware"}` | `session.mode {mode}`. `hardware` needs a connected device this session controls (it takes a free one): else `HW_NOT_CONNECTED` or `HW_BUSY`. In Phase 2 hardware mode moves nothing: `joints.command`, `joints.home` and `ik.solve` with `apply` answer `NOT_AVAILABLE` (§5) |

## 3. Simulation and kinematics

| Type | Payload | Reply / effect |
|---|---|---|
| `joints.command` | `{q: [..]}` | Clamped to limits, then the joints move there (see below); `state` messages |
| `joints.home` | `{}` | Moves to the home pose; `state` messages |
| `ik.solve` | `{ee?: "tool", target: {xyz: [x,y,z], rpy?: [r,p,y]}, apply?: true}` | `ik.result`; then, if `apply` (the default), the robot moves to `q` and `state` messages follow. `ee` defaults to the robot's first end effector. The seed is the last commanded pose |
| `fk.compute` | `{q: [..]}` | `fk.result {links: {name: [16 floats]}, ee: {name: [16 floats]}}`: row-major 4×4 world transforms. Doesn't move the robot |
| `path.play` | 📋 `{kind: "circle" \| "box" \| "lissajous", ee, speed}` | Streams `state`; `path.done`. Until paths come from the robot description, the browser plays them by sending `ik.solve` |
| `path.stop` | 📋 `{}` | — |

`target.rpy` (the tool orientation, fixed-axis roll-pitch-yaw) is only used by
robots with `ik.orientation: full`; other robots refuse it with `BAD_MESSAGE`,
because their robot file already fixes the orientation (`none` or `tool_down`).
A robot whose solver can't be used (an unknown plugin, or a robot the plugin
doesn't fit) answers `IK_UNAVAILABLE` with the reason.

```json
{ "v":1, "type":"ik.result", "re":"c-7",
  "ok": true, "ee": "tool", "q": [0.41, -1.02, 0.15],
  "requested": [0.30, 0.20, 0.30], "target": [0.30, 0.20, 0.30],
  "clamped": false, "error_m": 0.00002, "tilt_rad": 0.0,
  "iterations": 7, "solver": "dls", "ms": 2.1 }
```

`target` is `requested` after workspace projection (`clamped` says whether it
moved). When no solution is within tolerance, `ok` is `false` and `q` is the
closest pose; with `apply`, the robot still moves there, as in v4.

**Simulated motion.** Commands don't teleport the robot. All joints start
together, move in a straight line in joint space at their `limits.velocity`
(default 180°/s, or 0.25 m/s for prismatic joints) and arrive together. A new
command while moving starts from where the joints are
(`backend/src/robotic_simulator/joints/simulated.py`).

## 4. State stream (server → client)

Sent after every command, then at 60 Hz while the joints move, and once
more when they stop (`qd` all zero). In hardware mode it will be sent at the
telemetry rate, throttled to 60 Hz for the UI.

```json
{ "v":1, "type":"state", "t": 12.345,
  "mode": "simulation", "source": "simulated",
  "q": [0.41, -1.02, 0.15], "qd": [0, 0, 0],
  "q_cmd": [0.41, -1.02, 0.15],
  "ee": { "tool": [0.30, 0.20, 0.30] },
  "collision": { "ok": true, "pairs": [] } }
```

`t` is seconds since the session started. `ee` is the world position of each
end effector at `q`. `collision` is the backend interference check at `q`
(`collision/`, [SAFETY.md](SAFETY.md) rule 7): `pairs` lists the parts that
touch, by name, with `"floor"` for the floor.

The viewer applies `q` to its scene graph. From Phase 3 (`HardwareJoints`),
in hardware mode `q` is **measured** and `q_cmd` is **commanded** (drawn as
the ghost robot). In Phase 2, hardware mode moves nothing and `state` keeps
the last simulated pose (`source: "simulated"`).

## 5. Hardware (🟡 Phase 2, motion 📋 Phase 3)

One `DeviceManager` serves the whole backend
([HARDWARE_ABSTRACTION.md §3](HARDWARE_ABSTRACTION.md)); each WebSocket
session talks to it through `session/hardware.py`.

```mermaid
sequenceDiagram
    participant UI as Browser
    participant BE as Backend
    participant D as Device
    UI->>BE: hw.ports.list
    BE-->>UI: hw.ports {ports:[{port:"/dev/ttyUSB0", description:"CP2102", vid_pid, hint}]}
    UI->>BE: hw.connect {transport:"serial", port, baud:921600}
    BE->>D: HELLO, GET_CAPABILITIES, STOP (disable), GET_STATUS, SET_TELEMETRY
    BE-->>UI: hw.device {device:"dev1", status:"connected", info, capabilities, control:"you"}
    D-->>BE: TELEMETRY (50 Hz)
    BE-->>UI: hw.telemetry, hw.status (every second)
    UI->>BE: hw.map {joint:"q1", device:"dev1", channel:0, gear_ratio, direction, zero_offset}
    BE-->>UI: hw.mapping {joints:[...]}
    UI->>BE: hw.stop {}
    BE->>D: STOP (ahead of everything queued)
    BE-->>UI: hw.stopped {devices:["dev1"]}
```

**Requests**

| Type | Payload | Reply |
|---|---|---|
| `hw.ports.list` | `{}` | `hw.ports` |
| `hw.connect` | `{transport: "serial" \| "tcp" \| "fake", port?, baud?, host?, channels?}` | `hw.device`. `serial` needs `port` (`baud` default 921600); `fake` is an in-process simulated device with `channels` 1–7 (default 2); `tcp` answers `NOT_AVAILABLE` until Phase 4. The connecting session controls the device |
| `hw.disconnect` | `{device}` | `hw.device` with `status: "disconnected"`. The device gets `STOP` (`disable`) first. Controller only |
| `hw.map` | `{joint, device, channel, gear_ratio?, direction?, zero_offset?}` | `hw.mapping`. Stored in this session, no motion. Checked against the robot's moving joints and the device's channels; a channel maps to one joint. Without `device` and `channel` the joint is unmapped. Defaults: `gear_ratio` 1, `direction` 1, `zero_offset` 0 (rad or m): `actuator = (joint + zero_offset) × direction × gear_ratio`. A new robot or the device going away drops the affected entries (a new `hw.mapping` follows) |
| `hw.stop` | `{device?}` | `hw.stopped {devices}`. **Safe stop**, every device by default. Accepted from **every** session, controller or not, and handled the moment it arrives, ahead of anything queued ([SAFETY.md](SAFETY.md) rule 10). `HW_TIMEOUT` names a device that didn't acknowledge |
| `hw.clear_fault` | `{device, channel?}` | `hw.device` with the faults still latched. Controller only. Motion then needs a new enable (Phase 3) |
| `hw.enable` / `hw.disable` | `{}` | 📋 Phase 3: `NOT_AVAILABLE`. Enable will refuse while faults or unmapped joints exist |
| `hw.jog` | `{joint, delta}` | 📋 Phase 3: `NOT_AVAILABLE`. Small test moves in the connect wizard |

**Server messages**

| Type | Payload | When |
|---|---|---|
| `hw.device` | `{device, status: "connected" \| "disconnected", transport, info?, capabilities?, control: "you" \| "other" \| "none", faults: [{channel?, code}], telemetry: [field], reason?}` | After `session.hello` (one per connected device), and on connect, disconnect (with `reason`, e.g. unplugged), control changes and fault clears. `info` is the `HELLO_ACK` (`device`, `board`, `fw`, `protocol`, `uid`, `channels`), `capabilities` the `CAPABILITIES` (`watchdog_ms`, `max_telemetry_hz`, `features`, `channels`). A fault without `channel` is device-wide |
| `hw.mapping` | `{joints: [{joint, device, channel, gear_ratio, direction, zero_offset}]}` | After `hw.map`, and when entries are dropped |
| `hw.stopped` | `{devices}` | Reply to `hw.stop` |
| `hw.status` | `{device, link: "ok" \| "degraded" \| "lost", rtt_ms?}` | On every change and every second (status bar) |
| `hw.fault` | `{device, channel?, code, message}` | When the device reports a fault (fault banner). It stays latched until `hw.clear_fault` |
| `hw.telemetry` | `{device, t, channels: [{pos?, vel?, cur?, err?, out?}]}` | At the telemetry rate (50 Hz, capped by the device). `t` is the device clock in seconds; each channel has the fields `hw.device` lists in `telemetry`, with protocol names (`out` is the controller output). Dropped for a client that falls behind |

**One controller, many observers.** Every session receives every device's
events. The session that connects a device controls it; the others get
`control: "other"` and `HW_BUSY` for `hw.disconnect`, `hw.clear_fault` and
hardware mode, but their `hw.stop` works. When the controlling session closes,
its devices get `STOP` (`disable`) and are free (`control: "none"`); asking for
hardware mode takes a free device. When the last session closes, and when the
backend shuts down, every device gets `STOP` (`disable`) and is disconnected
([SAFETY.md](SAFETY.md) rule 5).

**Reconnecting** starts a new session: simulation mode, no mapping, no control.
A session in hardware mode that loses its device (unplugged, disconnected)
goes back to simulation mode with an unsolicited `session.mode`.

## 6. Error codes

| Code | When |
|---|---|
| `BAD_MESSAGE` | Invalid JSON, unknown type, wrong or unknown fields, wrong joint count, unknown end effector |
| `UNSUPPORTED_VERSION` | Missing or unknown `v` |
| `NO_ROBOT` | A command arrived before `session.load_robot` |
| `ROBOT_NOT_FOUND` / `ROBOT_INVALID` | Missing or invalid file (`details` lists the robots, or the file's problems) |
| `IK_UNAVAILABLE` | The robot's IK solver can't be used (unknown solver, or the robot doesn't fit it) |
| — | An unreachable IK target is not an error: `ik.result` has `ok: false` and the closest pose |
| `LIMIT_VIOLATION` | A command is outside the joint limits (clamped in sim, rejected in hw) |
| `COLLISION` | A hardware command would collide; rejected |
| `HW_NOT_CONNECTED` / `HW_BUSY` | No device (or the port can't be opened, or another protocol version), or another session controls it (or the port is already connected) |
| `HW_FAULT` | The device reported a fault; clear it first |
| `HW_TIMEOUT` | The device didn't acknowledge in time |
| `NOT_AVAILABLE` | Not in this phase yet: enabling, jogging and motion on hardware (Phase 3), `tcp` devices (Phase 4) |
| `INTERNAL_ERROR` | A backend bug; the message has the exception |

## 7. Types in code

- **Backend:** pydantic models in `backend/src/robotic_simulator/api/schemas.py`;
  the endpoint is `api/ws.py`, the per-connection logic `session/`
  (`session/hardware.py` for `hw.*`).
- **Frontend:** `frontend/src/api/messages.ts`, a discriminated union on `type`;
  the client is `frontend/src/api/ws.ts` (request/reply by `id`, `state`
  subscriptions, reconnect with backoff).
- **Contract test:** `backend/tests/contract/ws_examples.json` holds an example
  of every message type. `backend/tests/test_ws_contract.py` round-trips them
  through pydantic; `frontend/tests/unit/wsContract.test.ts` checks the same
  examples against the TypeScript types. Change all three together.
