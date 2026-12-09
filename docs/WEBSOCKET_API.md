# 🔌 Browser ↔ Backend API

> Status: ✅ `GET /api/robots` (Phase 1.5 Step 2) and ✅ `WS /ws` with the
> session, simulation, kinematics and state messages of §1–4 (Phase 1.5
> Step 5), except `path.*` (📋: the browser plays the robot file's
> `display.paths` with `ik.solve`). Hardware (§5): ✅ Phase 2 has ports,
> connect, mapping, STOP, faults, link status and telemetry; ✅ Phase 3
> (P3-T8) adds enabling, speed, jog, zero and motion on hardware, checked
> against the limits and for collisions. The UI for them is 📋 P3-T9/T10.
> ✅ Phase 4 (P4-T1): `hw.connect` over the network (`tcp`,
> [ADR-0010](adr/0010-tcp-transport.md)); ✅ the wizard's network step (P4-T9).
> ✅ Phase 4 (P4-T8): requests the device can't do are refused with
> `NOT_SUPPORTED` ([what the device can do](#what-the-device-can-do)); ✅ the UI
> follows the capabilities (P4-T9).
> ✅ Phase 7 ([§8](#8-motion-programs-jog-and-workspace--phase-7)): motion
> plans, programs (simulator only), the tool jog, the last move's CSV and
> the workspace cloud.
> The app uses only these. The v4 REST endpoints (`GET /api/config`,
> `POST /api/ik`, `POST /api/fk`) were removed in the Phase 1.5 final
> integration; `POST /api/report` stays for the browser self-test. Types:
> `frontend/src/api/messages.ts`.
> Server stack: [ADR-0005](adr/0005-backend-fastapi-websocket.md).

The backend listens on **`127.0.0.1:8000`** (localhost only).

| Channel | Used for |
|---|---|
| `GET /` | The built frontend |
| `GET /api/robots` | ✅ List robot files: `[{name, title, description, joints, problems, source}]`. `joints` is the number of moving joints; a file that fails to load has `joints: null` and its error messages in `problems`. `source` is `"builtin"` (shipped) or `"user"` (made in the [robot editor](ROBOT_EDITOR.md), ✅ Phase 6, [ADR-0019](adr/0019-editor-files-and-hardware-setup.md)) |
| `GET /api/robots/{name}` | ✅ One loaded, SI-normalized robot model ([format](ROBOT_DESCRIPTION.md#10-loaded-model-served-to-the-frontend)). `404 {detail, available}` for an unknown name, `422 {detail, problems}` for a file with errors |
| `GET /api/robots/{name}/workspace?n=3000` | ✅ Phase 7: the workspace as a point cloud ([§8](#8-motion-programs-jog-and-workspace--phase-7)) |
| `GET /api/motion/last.csv` | ✅ Phase 7: every sample of the last planned or played move ([§8](#8-motion-programs-jog-and-workspace--phase-7)) |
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

`hint` and `details` are optional. `details` is usually a list of short
lines, like above. A few errors send structure instead, so the UI can use the
values without reading text: `COLLISION` on the way to a target sends
`{"pairs": [["upper_arm", "floor"]], "at": 0.42}` (§6). A client that only
shows `details` can turn either shape into lines (`detailLines` in
`messages.ts`).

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
| `session.set_mode` | `{mode: "simulation" \| "hardware"}` | `session.mode {mode}`, then a `state` (with a robot loaded). `hardware` needs a connected device this session controls (it takes a free one): else `HW_NOT_CONNECTED` or `HW_BUSY`. In hardware mode nothing moves until `hw.enable` (§5): motion answers `HW_NOT_READY`. Leaving hardware mode sends `STOP` (`disable`) to the devices this session controls and goes back to simulated joints at the last measured pose |

## 3. Simulation and kinematics

| Type | Payload | Reply / effect |
|---|---|---|
| `joints.command` | `{q: [..]}` | Clamped to limits, then the joints move there (see below); `state` messages. In hardware mode: see §5, *Motion on hardware* (refused, not clamped) |
| `joints.home` | `{}` | Moves to the home pose; `state` messages. In hardware mode like `joints.command` |
| `ik.solve` | `{ee?: "tool", target: {xyz: [x,y,z], rpy?: [r,p,y]}, apply?: true}` | `ik.result`; then, if `apply` (the default), the robot moves to `q` and `state` messages follow. `ee` defaults to the robot's first end effector. The seed is the last commanded pose. In hardware mode, `apply: false` stays read-only; with `apply` the move is checked like `joints.command`, and a refusal replaces the `ik.result` |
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
(`backend/src/robotic_simulator/joints/simulated.py`). Programs (§8) play
planned motion instead, with the acceleration limits and a speed profile.

## 4. State stream (server → client)

Sent after every command, then at 60 Hz while the joints move, and once
more when they stop (`qd` all zero). In **hardware mode** it is sent at
**30 Hz all the time** (the measured joints can move without a command), and
dropped for a client that falls behind.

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

The viewer applies `q` to its scene graph. In hardware mode the state has
three more fields:

| Field | Meaning |
|---|---|
| `enabled` | The motors are enabled and motion is accepted (`hw.enable`) |
| `speed` | The speed cap, a fraction (0.05–1) of each joint's `limits.velocity` |
| `stale` | Only with `source: "hardware"`: no telemetry for 3 frame periods, so `q` is the last known value |

```json
{ "v":1, "type":"state", "t": 20.5, "mode": "hardware", "source": "hardware",
  "q": [0.0869, 0.785398], "qd": [0.21, 0], "q_cmd": [0.0872665, 0.785398],
  "ee": { "tip": [0.4251, 0.2104, 0.15] }, "collision": { "ok": true, "pairs": [] },
  "enabled": true, "speed": 0.25, "stale": false }
```

`source` is `"hardware"` from the first `hw.enable` on (`HardwareJoints`):
`q` and `qd` are **measured** (telemetry through the mapping) and `q_cmd` is
the last accepted target (the ghost robot). It stays so after `hw.disable` or
a fault, showing the measured pose. Before the first enable, and after leaving
hardware mode, a new robot or a new mapping, `source` is `"simulated"`.

## 5. Hardware (✅ Phase 2, motion ✅ Phase 3)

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
    UI->>BE: session.set_mode {mode:"hardware"}
    BE-->>UI: session.mode, then state (30 Hz from now on)
    UI->>BE: hw.enable
    BE->>D: CONFIGURE_JOINT (each mapped channel), ENABLE
    BE-->>UI: hw.motion {enabled:true, speed:0.25}
    UI->>BE: ik.solve {target} (or joints.command, hw.jog)
    Note over BE: limits, collision at the target, speed cap
    BE->>D: SET_POSITION {pos, vel_max} per channel
    BE-->>UI: ik.result, state {source:"hardware", q measured, q_cmd}
    UI->>BE: hw.stop {}
    BE->>D: STOP (ahead of everything queued)
    BE-->>UI: hw.stopped {devices:["dev1"]}
```

**Requests**

| Type | Payload | Reply |
|---|---|---|
| `hw.ports.list` | `{}` | `hw.ports` |
| `hw.connect` | `{transport: "serial" \| "tcp" \| "fake", port?, baud?, host?, channels?}` | `hw.device`. `serial` needs `port`, a string (`baud` default 921600). `tcp` is a device on the network (a Wi-Fi board, [ADR-0010](adr/0010-tcp-transport.md)): `host` is required, a name or an IPv4 or IPv6 address (`robot.local`, `192.168.1.40`, `fe80::1`; at most 253 characters, no `http://`, port or path), and `port` is a number 1–65535 (default **5757**). The backend connects out (it still listens on `127.0.0.1` only); it gives up after 2 s (`HW_TIMEOUT`), and a refused port or unknown name is `HW_NOT_CONNECTED` with the reason. A device that already has a client answers `# busy`: `HW_BUSY`, "another computer is connected to this device". `fake` is an in-process simulated device with `channels` 1–7 (default 2). The connecting session controls the device. `hw.ports.list` lists serial ports only: a network device's address is typed in |
| `hw.disconnect` | `{device}` | `hw.device` with `status: "disconnected"`. The device gets `STOP` (`disable`) first. Controller only |
| `hw.map` | `{joint, device, channel, gear_ratio?, direction?, zero_offset?}` | `hw.mapping`. Stored in this session, no motion. Checked against the robot's moving joints and the device's channels; a channel maps to one joint. The channel must list `position` in its `control` and `pos` in its `telemetry`, and the hardware profile in use (if any) must name a motor and encoder type it lists, else `NOT_SUPPORTED` ([below](#what-the-device-can-do)). Without `device` and `channel` the joint is unmapped. Defaults: `gear_ratio` 1, `direction` 1, `zero_offset` 0 (rad or m): `actuator = (joint + zero_offset) × direction × gear_ratio`. A new robot or the device going away drops the affected entries (a new `hw.mapping` follows). Refused with `HW_NOT_READY` while the motors are enabled (`hw.disable` first); a change while disabled goes back to simulated joints until the next `hw.enable` |
| `hw.stop` | `{device?}` | `hw.stopped {devices}`. **Safe stop**, every device by default. Accepted from **every** session, controller or not, and handled the moment it arrives, ahead of anything queued ([SAFETY.md](SAFETY.md) rule 10). `HW_TIMEOUT` names a device that didn't acknowledge |
| `hw.clear_fault` | `{device, channel?}` | `hw.device` with the faults still latched. Controller only. Motion then needs a new `hw.enable` ([SAFETY.md](SAFETY.md) rule 4) |
| `hw.enable` | `{}` | `hw.motion {enabled: true, speed: 0.25}`. Checks, in order: hardware mode, a robot, **every moving joint mapped** (`HW_NOT_READY`, `details`: the unmapped joints), every mapped device connected and controlled by this session (`HW_NOT_CONNECTED`, `HW_BUSY`), **no fault latched** on a mapped channel or device-wide (`HW_FAULT`, `details`: `"dev1 channel 1: ENCODER"`), **every mapped joint homed** on a device that lists `set_zero` (the device's `STATUS` says `homed`; else `HW_NOT_HOMED`, `details`: the joints; SAFETY.md rule 8), a position in the telemetry of every mapped channel (waits up to 0.5 s, else `HW_NOT_READY`), that position inside the joint limits (`HW_NOT_READY`). Then `CONFIGURE_JOINT` per mapped channel (limits from the robot file: `lower`, `upper`, `velocity` and `acceleration` are all needed, else `HW_NOT_READY` naming them) and `ENABLE`. A mapped channel the device reports still enabled (holding after a `STOP`, or after a fault on another channel) gets `DISABLE` first, because `CONFIGURE_JOINT` needs it off. The command starts at the measured pose and the **speed cap at 25 %** (rule 9), after every enable. Already enabled: the same reply, nothing sent |
| `hw.disable` | `{}` | `hw.motion {enabled: false}`. `DISABLE` to every mapped channel (`STOP disable` if that fails). The joint source stays `"hardware"`, so `state` keeps the measured pose. Without motors enabled: the same reply, nothing sent |
| `hw.speed` | `{fraction}` | `hw.motion {enabled, speed}`. The speed cap, 0.05–1 of each joint's `limits.velocity` (outside: `BAD_MESSAGE`). Enabled only (`HW_NOT_READY`); every `hw.enable` resets it to 0.25 |
| `hw.jog` | `{joint, delta}` | `state` with `re`. Moves one joint by `delta` (rad or m) from its last command, the others hold: at most **5° (0.0873 rad)** for revolute joints, **5 mm (0.005 m)** for prismatic ones; more is `BAD_MESSAGE`. Hardware mode and motors enabled (`HW_NOT_READY`), then checked like any move (below). For the connect wizard's test step |
| `hw.set_zero` | `{joint, value?}` | `hw.zeroed {joint, device, channel, value, actuator}`. The joint's channel gets `SET_ZERO` with the actuator position of joint position `value` (rad or m, default 0) through the mapping: the joint reads `value` from now on. Only with the **motors disabled** (`HW_NOT_READY`, rule 8); the joint must be mapped (`HW_NOT_READY`), the device must list `set_zero` in its `features` (`NOT_SUPPORTED`; the hint suggests `zero_offset` in `hw.map` instead), `value` inside its limits (`OUT_OF_LIMITS`), the device controlled by this session (`HW_BUSY`) |

**Server messages**

| Type | Payload | When |
|---|---|---|
| `hw.device` | `{device, status: "connected" \| "disconnected", transport, info?, capabilities?, control: "you" \| "other" \| "none", faults: [{channel?, code}], telemetry: [field], telemetry_hz?, reason?}` | After `session.hello` (one per connected device), and on connect, disconnect (with `reason`, e.g. unplugged, or the network connection lost), control changes and fault clears. `transport` describes the link: `{kind: "serial", port, baud}` or `{kind: "tcp", host, port}`. `info` is the `HELLO_ACK` (`device`, `board`, `fw`, `protocol`, `uid`, `channels`), `capabilities` the `CAPABILITIES` (`watchdog_ms`, `max_telemetry_hz`, `features`, `channels`; a channel's optional `gains` lists the names `hw.gains` takes, Phase 5). `telemetry_hz` is the rate the device was asked for (✅ P5-T6; omitted when telemetry is off; `hw.telemetry_rate` changes it). A fault without `channel` is device-wide |
| `hw.mapping` | `{joints: [{joint, device, channel, gear_ratio, direction, zero_offset}]}` | After `hw.map`, and when entries are dropped |
| `hw.motion` | `{enabled, speed}` | Reply to `hw.enable`, `hw.disable` and `hw.speed`. Also sent on its own when motion ends without being asked: a fault on a mapped device, leaving hardware mode, a new robot, the device going away |
| `hw.zeroed` | `{joint, device, channel, value, actuator}` | Reply to `hw.set_zero` |
| `hw.stopped` | `{devices}` | Reply to `hw.stop` |
| `hw.status` | `{device, link: "ok" \| "degraded" \| "lost", rtt_ms?}` | On every change and every second (status bar) |
| `hw.fault` | `{device, channel?, code, message}` | When the device reports a fault (fault banner). It stays latched until `hw.clear_fault` |
| `hw.telemetry` | `{device, t, channels: [{pos?, vel?, cur?, err?, out?}]}` | At the telemetry rate (50 Hz, capped by the device). `t` is the device clock in seconds; each channel has the fields `hw.device` lists in `telemetry`, with protocol names (`out` is the controller output). Dropped for a client that falls behind. ✅ Since P5-T6 at most **100 per second per device** reach the browser (the newest frame wins), whatever the device's rate; the joints and the recorder get every frame |

**One controller, many observers.** Every session receives every device's
events. The session that connects a device controls it; the others get
`control: "other"` and `HW_BUSY` for `hw.disconnect`, `hw.clear_fault` and
hardware mode, but their `hw.stop` works. When the controlling session closes,
its devices get `STOP` (`disable`) and are free (`control: "none"`); asking for
hardware mode takes a free device. When the last session closes, and when the
backend shuts down, every device gets `STOP` (`disable`) and is disconnected
([SAFETY.md](SAFETY.md) rule 5).

**Reconnecting** starts a new session: simulation mode, no mapping, no control,
motors disabled (rule 1: every enable is explicit).
A session in hardware mode that loses its device (unplugged, disconnected)
goes back to simulation mode with an unsolicited `session.mode`.

**Motion on hardware** (Phase 3, [SAFETY.md](SAFETY.md)). Once enabled,
`joints.command`, `joints.home`, `ik.solve` with `apply` and `hw.jog` move
the hardware through `HardwareJoints`. Every target is checked first, and a
refused one sends **nothing** to the device:

1. **Joint limits:** a target outside them is refused with `OUT_OF_LIMITS`
   (`details`: `"shoulder: 3 is outside [-2.61799, 2.61799] rad"`). Unlike
   simulation, nothing is clamped.
2. **Collisions:** the interference check at the target (rule 7); a target
   that collides with the robot itself or the floor is refused with
   `COLLISION` (`details`: the pairs, `"upper_arm and floor"`). So is a move
   that would collide on the way there, from the last command, along the
   motion the device is predicted to make: the synchronized speeds of point 3,
   each joint on its own speed ramp (`limits.acceleration`), which bends off
   the straight joint-space line (`details`: `{pairs, at}`, §6).
3. **Speed:** each joint's cap is `speed` × its `limits.velocity` (through
   the gear ratio). The moves are **synchronized** (P4-H1): the joint that
   needs longest runs at its cap, and every other joint's `SET_POSITION`
   carries the lower `vel_max` that makes it arrive at the same time with its
   `limits.acceleration`, so no joint goes above its cap. The device enforces
   the acceleration and limits sent in `CONFIGURE_JOINT` (rule 2).

Before `hw.enable`, after `hw.disable` and after a fault, motion answers
`HW_NOT_READY`. A setpoint the device refuses later (other than one a `STOP`
discarded) comes as an unsolicited `error` (`HW_FAULT`, or `HW_TIMEOUT`).

**What ends motion.** A **fault** on a mapped device (rule 4), or a
**`hw.stop`** from any session (rule 10), while enabled: the session forgets
*enabled* (`hw.motion {enabled: false}`, after the `hw.fault`), and setpoints
sent earlier are never retried. The device decides what its channels do (the
fault's action; `STOP` decelerates and holds). Motion needs `hw.enable` again,
after `hw.clear_fault` for a fault; it starts from the measured pose, so it
never resumes the interrupted move. **Leaving hardware mode**, **loading a
robot**, **losing control** or the **device going away**: `STOP` (`disable`)
to every device the session still controls, then simulated joints at the last
measured pose (`hw.motion {enabled: false}` if it was enabled). **Closing the
socket**: the manager sends `STOP` (`disable`) (rule 5).

### What the device can do

Every board tells the backend what it can do when it connects: its
`CAPABILITIES` ([DEVICE_PROTOCOL.md §4](DEVICE_PROTOCOL.md#4-capabilities-example)),
which `hw.device` passes on as `capabilities`. A small board may have no
`set_zero`, a channel that only takes speeds, or one encoder type. The
backend checks a request against them **before it sends anything**. When the
board can't do it, the answer is `NOT_SUPPORTED`, with what is missing in
plain words and a `hint` with what to do instead:

| Request | Refused when | `details` |
|---|---|---|
| `hw.set_zero` | The device's `features` has no `set_zero` | the device's features |
| `hw.map` | The channel's `control` has no `position` (joints are moved by position) | the channel's control modes |
| `hw.map` | The channel's `telemetry` has no `pos` (the backend must see where the joint is) | the channel's telemetry fields |
| `hw.map`, using a hardware profile | The profile names a `motor` or `encoder` `type` the channel doesn't list | one line per problem: the channel, the type asked for, the types it supports |

```json
{ "v": 1, "type": "error", "re": "c-23", "code": "NOT_SUPPORTED",
  "message": "device 'dev1' can't set a zero: set_zero isn't in its features (pid_tuning)",
  "hint": "Give the joint's zero in the mapping instead (hw.map zero_offset)",
  "details": ["pid_tuning"] }
```

Good to know:

- **Motion and `hw.jog`** can't reach a channel without position control:
  they need every joint mapped, and `hw.map` refuses such a channel.
- **Telemetry speed.** The backend asks every device for telemetry at 50 Hz,
  or at the device's `max_telemetry_hz` if that is lower. It never asks for
  more by itself. ✅ `hw.telemetry_rate` (P5-T6, [below](#control-and-analysis--phase-5))
  sets another rate, up to `max_telemetry_hz`.
- **Hardware profiles** ([HARDWARE_ABSTRACTION.md §5](HARDWARE_ABSTRACTION.md#5-hardware-profile-separate-from-the-robot-file))
  are given to the session in the backend (`SessionHardware.use_profile`);
  no WebSocket message loads one yet. A profile is checked against every
  connected device when it is given (refused as a whole, `NOT_SUPPORTED`),
  then at each `hw.map` and `hw.enable`. A profile that names no `type`
  keeps the board's own settings and passes. The robot file's `hardware:`
  defaults name no types, so they always pass.
- A board that is asked anyway (another client, an older backend) refuses
  with `NACK CONFIG`, which reaches the UI as `HW_FAULT`. FakeDevice does the
  same, and can describe a smaller board for tests (`features`, per channel
  `motor`, `encoder`, `control`, `telemetry`, and `max_telemetry_hz`; see
  `hardware/devices/fake.py`).

### Control and analysis (✅ Phase 5)

The messages for tuning a joint's controller, recording telemetry and
analysing it (ADRs
[0011](adr/0011-live-gain-tuning.md), [0012](adr/0012-telemetry-recording-and-analysis.md),
[0013](adr/0013-step-test-through-the-motion-path.md)). The types are in place
(P5-T1) and every request works (✅ P5-T6). Recording ids come from
`hw.recording` and `hw.step_result`; a recording is downloaded as CSV from
`GET /api/recordings/{id}.csv` (P5-T5; no list endpoint). The backend keeps
the last 20 recordings, from every tab.

| Type | Payload | Reply |
|---|---|---|
| `hw.telemetry_rate` | `{device, hz}` | `hw.device` with `telemetry_hz`. `hz` ≥ 1 and ≤ the device's `max_telemetry_hz`, else `NOT_SUPPORTED`. The browser still gets ≤ 100 `hw.telemetry` per second. Controller only (`HW_BUSY`) |
| `hw.gains` | `{joint, gains: {name: value}, confirm?}` | `hw.gains {joint, device, channel, gains}`, every gain of the channel whose value the backend knows, after the change. Sends `SET_GAINS` ([DEVICE_PROTOCOL.md §3](DEVICE_PROTOCOL.md#3-messages)), motors enabled or not. Values finite and ≥ 0 (else `BAD_MESSAGE`). The joint mapped (`HW_NOT_READY`); the device lists `pid_tuning` and the channel's `gains` lists every name (`NOT_SUPPORTED`); controller only (`HW_BUSY`). A value **more than 10× its current one**, or non-zero where `kp` / `pos_gain` was 0, is refused with **`CONFIRM_NEEDED`** unless `confirm: true`, so a typo like 400 for 4 needs a second click. The current value is the one the backend last sent (`pid` in `CONFIGURE_JOINT`, or `SET_GAINS`); a gain it never sent has the device's own default, which protocol v0 can't read, so its first change needs `confirm` too. Nothing is sent when refused |
| `hw.record.start` | `{seconds?}` | `hw.recording` (`recording: true`, `frames: 0`). Records every mapped joint's telemetry (the joints of this tab's `hw.map`, motors on or off); stops by itself after `seconds` (0–60, default 60) with an unsolicited `hw.recording` (`recording: false`). One at a time: this tab's new start stops its last; while another tab records, `HW_BUSY` (so is a tab watching a device another tab controls). No robot: `NO_ROBOT`; no joint mapped: `HW_NOT_READY` |
| `hw.record.stop` | `{}` | `hw.recording` (`recording: false`) with the frames and seconds recorded. A recording that has already stopped (by itself) is answered again; this tab never having recorded is `BAD_MESSAGE` |
| `hw.step` | `{joint, delta}` | `hw.step_result`. A step test ([ADR-0013](adr/0013-step-test-through-the-motion-path.md)): a `hw.jog` by `delta`, refused exactly like one, with nothing sent (hardware mode and motors enabled `HW_NOT_READY`, ≤ 5° / 5 mm `BAD_MESSAGE`, limits `OUT_OF_LIMITS`, target and path `COLLISION`; the speed cap applies), and `HW_BUSY` from a tab watching the device. A `delta` of 0 is `BAD_MESSAGE` (no step to measure). Then recorded until the joint has stayed **0.3 s** inside the 2 % band around the target, or **3 s**, from **0.1 s** before the step; the reply comes after that. The step starts when the setpoint was sent; the metrics are on `pos` against the target (the joint's command plus `delta`), the tracking error is `pos + err − pos` after the start (against the target when `err` isn't streamed). The recording (`joints`: the stepped joint) is kept and downloadable like the others. A step that can't be measured (e.g. no movement recorded) is `BAD_MESSAGE` with the reason |
| `analysis.filter` | `{recording, joint, field, kind, params?}` | `analysis.series`. `field`: a telemetry field or `target` (`pos + err`). `kind: "low_pass"`, params `{cutoff_hz, zero_phase?}` (`zero_phase` default true); `kind: "kalman"` on `pos` or `target`, params `{q, r?}`: without `r`, from the encoder's `cpr` in the hardware profile in use, else estimated from the data (second differences). Missing or unknown params, an unknown recording or joint (`details`: the recording's joints), or a field the device didn't stream is `BAD_MESSAGE` |
| `analysis.sysid` | `{recording, joint, model: "fopdt" \| "dc_motor"}` | `analysis.model`. `fopdt` fits `K/(τs+1)·e^(−θs)` on velocity, `dc_motor` `K/(s(τs+1))` on position. The input is the controller output `out`, or without it the setpoint's speed (from `pos + err`). Data too short or too flat is `BAD_MESSAGE` with the reason |

| Server message | Payload |
|---|---|
| `hw.gains` | `{joint, device, channel, gains}` |
| `hw.recording` | `{recording: {id, joints, fields, seconds, frames, recording, csv}}`. `csv` is the download path, `/api/recordings/{id}.csv` |
| `hw.step_result` | `{joint, recording, metrics: {initial, target, rise_time?, overshoot, peak_time?, settling_time?, steady_state_error, band}, tracking: {rms, max_abs, mean_abs, samples}, series}`. Times in s from the step's start, `overshoot` in % of the step; a missing time didn't happen (never settled). `series`: `target` (the commanded ramp, `pos + err`; without `err`, the step as asked for), `pos`, and `err` when streamed. The input is the device's trajectory, limited by the joint's velocity and **acceleration**, so on a short step a stiffer `kp` mostly follows the ramp closer rather than overshooting (ADR-0013) |
| `analysis.series` | `{recording, joint, field, kind, series}`: the filtered signal; for `kalman` also its velocity |
| `analysis.model` | `{recording, joint, model, params, units, r2, series}`: the parameters with their units, R², and the data with the model's response for an overlay |

A **series** is `{name, unit, t: [s], y: [...]}`, at most 2,000 points
(decimated), times from the recording's start.

```json
{ "v": 1, "type": "error", "re": "c-42", "code": "CONFIRM_NEEDED",
  "message": "kp 40 is more than 10 times its current value (2.5), so nothing was sent",
  "hint": "Check the value, then send it again with confirm",
  "details": { "gains": { "kp": { "current": 2.5, "requested": 40.0 } } } }
```

## 6. Error codes

| Code | When |
|---|---|
| `BAD_MESSAGE` | Invalid JSON, unknown type, wrong or unknown fields, wrong joint count, unknown end effector |
| `UNSUPPORTED_VERSION` | Missing or unknown `v` |
| `NO_ROBOT` | A command arrived before `session.load_robot` |
| `ROBOT_NOT_FOUND` / `ROBOT_INVALID` | Missing or invalid file (`details` lists the robots, or the file's problems) |
| `IK_UNAVAILABLE` | The robot's IK solver can't be used (unknown solver, or the robot doesn't fit it) |
| — | An unreachable IK target is not an error: `ik.result` has `ok: false` and the closest pose |
| `OUT_OF_LIMITS` | Hardware mode: a target outside the joint limits; nothing was sent (`details`: each joint). Simulation clamps instead. Also `hw.set_zero` with a `value` outside the limits |
| `COLLISION` | Hardware mode: the robot would collide (itself or the floor); nothing was sent. **At the target**, `details` lists the pairs: `["upper_arm and floor"]`. **On the way there**, `details` is `{pairs, at}`: `{"pairs": [["upper_arm", "floor"]], "at": 0.42}`, the parts that would touch and how far along the move the first contact is (0 = the last command, 1 = the target). `at` is the fraction of the move *time* along the motion the device is predicted to make (each joint on its own speed ramp), rounded to 4 decimals |
| `HW_NOT_CONNECTED` / `HW_BUSY` | No device (or the port can't be opened, a network device refused the connection or its name is unknown, or another protocol version), or another session controls it (or the port or address is already connected, or a network device has another computer connected: "another computer is connected to this device") |
| `HW_FAULT` | A fault is latched (`hw.enable`: clear it first), or the device refused a request |
| `HW_TIMEOUT` | The device didn't acknowledge in time, or a network device didn't accept the connection within 2 s |
| `HW_NOT_READY` | Hardware motion isn't possible yet: not in hardware mode, motors not enabled (motion, `hw.jog`, `hw.speed`), unmapped joints, no position telemetry, the robot file lacks limits, a position outside the limits, a mapping change or `hw.set_zero` while enabled |
| `HW_NOT_HOMED` | `hw.enable` while a mapped joint isn't homed (`details`: the joints). Zero each with `hw.set_zero`, motors off. A device without `set_zero` in `features` is exempt ([SAFETY.md](SAFETY.md) rule 8) |
| `NOT_SUPPORTED` | The device can't do it, by its `CAPABILITIES`; nothing was sent. `hw.set_zero` without `set_zero` in `features`; `hw.map` to a channel without `position` control or `pos` telemetry, or with a profile's motor or encoder type the channel doesn't list ([§5, What the device can do](#what-the-device-can-do)) |
| `NOT_AVAILABLE` | Not in this version yet: a valid request whose handler hasn't landed (none today; Phase 5's control and analysis requests answered it until P5-T6, [§5](#control-and-analysis--phase-5), and Phase 7's area G ones until P7-T20/T23/T25, [§9](#9-motor-lab-and-calibration--phase-7-area-g)) |
| `BENCH_NOT_CONFIRMED` | A calibration move, autotune step or test pattern on a device before `hw.bench.confirm` (or after STOP, a fault, a reconnect or a new robot cleared it); nothing was sent ([SAFETY.md](SAFETY.md) rule 11, [§9](#9-motor-lab-and-calibration--phase-7-area-g)) |
| `CONFIRM_NEEDED` | `hw.gains`: a gain more than 10× its current value (or non-zero where `kp` / `pos_gain` was 0); nothing was sent. Send it again with `confirm: true`. `details` is `{gains: {name: {current, requested}}}`, each gain held back; `current` is `null` when the backend doesn't know it (✅ P5-T6). Also `hw.enable` on a robot with RC servos without the confirmed list (`details: {servos: {joint: park}}`, rule 12) (✅ P7-T20). `hw.calib.autotune` past 10× a gain is not an error: its result says `stopped: "confirm"` |
| `SIM_ONLY` | `program.run` in hardware mode: programs play in the simulator only ([ADR-0030](adr/0030-motion-programs-in-the-backend.md), [§8](#8-motion-programs-jog-and-workspace--phase-7)) |
| `INTERNAL_ERROR` | A backend bug; the message has the exception |

## 7. Types in code

- **Backend:** pydantic models in `backend/src/robotic_simulator/api/schemas.py`;
  the endpoint is `api/ws.py`, the per-connection logic `session/`
  (`session/hardware.py` for `hw.*`).
- **Frontend:** `frontend/src/api/messages.ts`, a discriminated union on `type`;
  the client is `frontend/src/api/ws.ts` (request/reply by `id`, `state`
  subscriptions, reconnect with backoff).
- **Contract test:** `backend/tests/contract/ws_examples.json` and
  `ws_examples.p5.json` (Phase 5's messages) hold an example of every message
  type. `backend/tests/test_ws_contract.py` round-trips them through pydantic;
  `frontend/tests/unit/wsContract.test.ts` and `wsContract.p5.test.ts` check
  the same examples against the TypeScript types. Change them together.

## 8. Motion, programs, jog and workspace (✅ Phase 7)

Planning lives in the backend (`backend/src/robotic_simulator/motion/`,
[ADR-0030](adr/0030-motion-programs-in-the-backend.md)); the browser draws
and edits, it never interpolates poses. **Programs play in the simulator
only** (owner, 2026-12-08). Types: `MotionPlan` … `ProgramDone` in
`schemas.py` / `messages.ts`; examples in `ws_examples.p7.json`.

**Moves.** Every move goes from rest to rest on one speed profile:
`trapezoid` (constant acceleration, the time-optimal ramp) or `quintic`
(smooth acceleration). `speed` (0–1, the UI's speed %) scales each joint's
`limits.velocity` by `speed` and its `limits.acceleration` by `speed²`, so
50 % is the same move in twice the time. A joint without
`limits.acceleration` reaches full speed in 0.25 s. **`joint`**: every joint
on the same profile, so they stay on the straight joint-space line and
arrive together; the slowest joint sets the time. **`linear`**: the tool
(`ee`, default the first end effector) on a straight line from its pose at
the start to its pose at `q`: IK every 5 mm or 2° seeded with the previous
solution, the orientation by slerp (robots with `ik.orientation: full`),
timed so no joint exceeds its limits. It ends at the IK solution for the
target pose (normally `q`). It fails when the line leaves the reachable
space, hits a joint limit, enters a keep-out zone or flips the arm (a joint
turns more than 20° between two solutions: a singularity). Plans are
sampled at 100 Hz.

| Type (client → server) | Payload | Reply |
|---|---|---|
| `motion.plan` | `{q, start?, move?: "joint" \| "linear", speed?: 1, profile?: "trapezoid", ee?}` | `motion.planned {ok, move, profile, duration, analysis, collision?}`. Plans one move from `start` (default: the last commanded pose); **nothing moves**, so it works in both modes. `collision`: the first contact on the way, `{pairs, t}` (s); the plan is still returned. A linear move that can't be made: `ok: false`, `reason` (plain words) and `done` (m along the line before it failed), `duration: 0` |
| `program.check` | `{program}` | `program.checked {ok, duration, segments: [{index, move, start, duration, dwell}]}`, planned from where the robot is (`q_cmd`) and checked for collisions along the whole timeline. `ok: false` with `reason` and `segment` (0-based waypoint) when a segment can't be planned (a waypoint outside the limits, a linear segment that fails), or with `collision {pairs, t, segment}` |
| `program.run` | `{program, loop?: false, playback?: 1}` | Checked like `program.check`, then `program.checked`, `state` at 60 Hz (dwells included), `program.progress {t, segment, duration, cycle}` at most 10 per second, and `program.done {reason: "finished", t, analysis}`. Refused before anything moves: `SIM_ONLY` in hardware mode; `COLLISION` with `details {pairs, t, segment}`; `OUT_OF_LIMITS` (a waypoint outside the limits) or `BAD_MESSAGE` (a segment that can't be planned) with the reason. `playback` (0.1–4) plays the same plan faster or slower. `loop`: the first pass goes from where the robot is; every later pass from the last waypoint back to the first (planned and checked before it starts) until `program.stop` |
| `program.stop` | `{}` | `program.done {reason: "stopped", t, message}`, then `state`: the robot stays at the current sample. With no program playing: `program.done` with `t: 0` and `message: "no program is playing"` |
| `ik.jog` | `{frame?: "world" \| "tool", dxyz?: [m], drpy?: [rad], ee?}` | `ik.result`, then `state`. The target is the tool's pose at `q_cmd` moved by `dxyz` and turned by `drpy` (fixed-axis roll-pitch-yaw; only with `ik.orientation: full`, else `BAD_MESSAGE`) in the world frame or the tool's own, solved by the robot's IK seeded at `q_cmd`. Each axis at most 50 mm / 15°. The robot moves only when IK reaches the target (`ok`). Simulator: a short move like `joints.command`. **Hardware**: at most 5 mm and 5° per jog (`BAD_MESSAGE`), motors enabled (`HW_NOT_READY`), then the checks of every hardware move before anything is sent (`OUT_OF_LIMITS`, `COLLISION`, the speed cap) |

A program is the JSON file `program/0.1`
([schema](schema/program-0.1.json)): `{schema, name?, robot, joint_order,
ee?, waypoints: [{name?, q, move?, speed?, dwell?, profile?}]}`, joint values
in SI in the robot's `joint_order`. A program for another robot or other
joints (or a waypoint with the wrong number of values) is refused with
`BAD_MESSAGE`. The first waypoint is reached from wherever the robot is.

**What ends a program.** `program.stop`; another motion request
(`joints.command`, `joints.home`, `ik.solve` with `apply`, `ik.jog`); a new
robot; a change of mode. The `program.done {reason: "stopped"}` comes first
in that request's replies.

**The analysis** (`analysis` in `motion.planned` and `program.done`):
`duration` (s), `path_length` (m, along the tool's path), `peak_tool_speed`
(m/s), `peak_joint_speeds` (in `joint_order`) and `series`: each joint's
position (`name`: the joint) and speed (`"<joint> speed"`), and
`"tool speed"`, at most 2,000 points each. `csv` is
**`GET /api/motion/last.csv`**: every sample of the last move this backend
planned (`motion.plan`) or played to the end (`program.done`): a `#` header
(robot, tool, units), then `t,<joint>…,<joint>_speed…,x,y,z,tool_speed`, SI
units; 404 before the first one.

**The workspace.** **`GET /api/robots/{name}/workspace?n=3000`** (1 ≤ `n` ≤
20,000): `n` joint vectors drawn uniformly within the joint limits (a fixed
seed, so the same robot always gives the same cloud; a continuous joint over
one turn), the first end effector's world position for each:
`{points: [[x, y, z], …], reach, horizontal_reach, z_range: [lo, hi]}`, m,
rounded to 0.1 mm. `reach` and `horizontal_reach` are measured from the base
link's origin. Contacts are not removed. 3,000 points take well under a
second (`kinematics/reach.py`). `404 {detail, available}` for an unknown
robot, `422` for a file with errors.

## 9. Motor lab and calibration (✅ Phase 7, area G)

The bench tools of Phase 7 ([ADR-0029](adr/0029-calibration-moves-and-automatic-tuning.md);
servos and encoder-only joints [ADR-0026](adr/0026-rc-servo-and-encoder-only-channels.md);
gains and the profile [ADR-0027](adr/0027-settings-saved-to-the-profile.md)).
✅ In the backend against FakeDevice (P7-T20, P7-T23, P7-T25); the screens
come with the new UI. Types: `HwBenchConfirm` … `AnalysisEncoderCompare` in
`schemas.py` / `messages.ts`; examples in `ws_examples.p7.json`.

**Safety** ([SAFETY.md](SAFETY.md) rules 11 and 12). Every calibration
move, autotune step and test pattern **on a device** needs this session's
bench confirmation (`hw.bench.confirm`), else `BENCH_NOT_CONFIRMED` and
nothing is sent. It is cleared by STOP, a fault, a disconnect or new
connection, a new robot and closing the tab; an unsolicited `hw.bench
{confirmed: false, reason}` says why. Every bench move is **≤ 15° (15 mm)**
from where it started, at **≤ 25 %** of the joint's velocity limit. Settings
are saved to the **hardware profile** (`<user folder>/profiles/<name>.yaml`),
never to the board's flash. After a save the profile written becomes the
one in use, and the session's mapping takes what was saved (`hw.mapping`
follows).

**Calibration steps** run on one joint with the motors **disabled**
(`HW_NOT_READY` otherwise): the backend configures that channel alone, with
a window of 15° + 5° around its start and 25 % of the speed and
acceleration, makes the move and disables it again. One step at a time
(`HW_BUSY`). A joint not mapped is `HW_NOT_READY`; a tab watching the
device `HW_BUSY`. What a step found is kept in the session until
`hw.calib.save`.

| Type (client → server) | Payload | Reply |
|---|---|---|
| `hw.bench.confirm` | `{on_bench: true, estop_in_reach: true}` | `hw.bench {confirmed: true}`. Both fields must be `true` (`BAD_MESSAGE`) |
| `hw.calib.wiring` | `{joint, seconds?: 10}` | Motors off, no motion: the user turns the joint by hand. `hw.calib.progress {data: {motor, joint}}` as each encoder sees it move (a tick each), then `hw.calib.result {findings: {motor, joint, opposite}}`; two encoders counting opposite ways propose `encoder2_invert` |
| `hw.calib.direction` | `{joint, observed?}` | A 5° move: a `TEST_MOVE` (duty ≤ 0.25, MCU-driven motors) or a closed-loop jog (drives with their own loop), there and back. `findings.motor`: `as_model`, `reversed`, `unknown`; `motor_encoder` / `joint_encoder: "reversed"`. Proposes `encoder_invert`, `encoder2_invert`, or (an open-loop motor turning the wrong way) `regenerate_sketch: true`. When the encoders can't tell (`ok: false`, the message asks), send again with `observed: "as_model" \| "reversed"`, the user's check by eye: no motion; `reversed` proposes `direction` flipped |
| `hw.calib.gear` | `{joint}` | A joint with `encoder2` (else `NOT_SUPPORTED`, use the protractor): −15°, 0, +15°, 0; the motor encoder against the joint encoder, both readings approached forward. `findings {configured, measured}`; proposes `gear_ratio` |
| `hw.calib.protractor` | `{joint, move}` then `{joint, measured}` | `move` (≤ 15° / 15 mm, else `BAD_MESSAGE`) makes the move; `measured`, what the user read, gives `findings {configured, measured}` and proposes `gear_ratio` = configured × move / measured |
| `hw.calib.zero` | `{joint, value?: 0}` | Absolute joint encoders only (`as5047_spi`, `as5600` in the profile): proposes the `zero_offset` that makes the position read `value`. An incremental encoder answers `ok: false` (zero it with `hw.set_zero` every session, rule 8). No motion |
| `hw.calib.mark_end` | `{joint, end: "lower" \| "upper"}` | Motors off, the joint moved by hand to that end: proposes the limit there less 2° (2 mm), **only narrower** than the robot file (else `ok: true` with nothing proposed). An end past the other end is `BAD_MESSAGE` |
| `hw.calib.autotune` | `{joint, action?: "run", step?, overshoot?: 10, max_runs?: 6, confirm?}` | `run`: up to `max_runs` step tests of `step` (≤ 5° / 5 mm, default 5°), out and back, doubling `kp` (`pos_gain`) while the overshoot stays under `overshoot` % (halving when the first run overshoots). Each run sends `hw.calib.progress {data: {overshoot, settling_time, iae, gains}}`. A gain above **10× its start** stops with `findings.stopped: "confirm"` and `needs_confirm`; send again with `confirm: true`. The result: `findings {runs, stopped}`, the best gains proposed. `keep` keeps them (for the save), `discard` sends back the starting ones. The starting gain must be known (profile `pid` / `gains`, or `GET_GAINS`; else `HW_NOT_READY`) |
| `hw.calib.save` | `{joints?, profile?}` | `hw.profile_saved`. Writes what the steps found, and a `calibrated {date, steps}` block per joint, to `profile` (a name: `[a-z0-9_-]`, ≤ 64), or the profile in use. Neither: `BAD_MESSAGE`. No step run: `BAD_MESSAGE`. A profile that wouldn't load afterwards is not written (`BAD_MESSAGE` with the reason) |
| `hw.gains.read` | `{joint}` | `hw.gains {…, source: "device"}`: the channel's live gains by `GET_GAINS`. `NOT_SUPPORTED` without `get_gains` in `features` |
| `hw.gains.save` | `{joint, profile?}` | `hw.profile_saved {saved: ["<joint>: gains"]}`: the gains the backend last applied (or read) written to the profile's channel. Nothing is sent to the device. None known: `HW_NOT_READY` |
| `hw.pattern.start` | `{joint, kind: "sine" \| "triangle" \| "back_and_forth", amplitude, period, cycles?: 1}` | `hw.pattern {running: true, recording}`. Generated in the backend around the joint's command, 50 setpoints per second; back at the start after each period. Checked first: limits (`OUT_OF_LIMITS`) and collisions over one period (`COLLISION`). **On a device**: bench confirmation, motors enabled (`HW_NOT_READY`), not an encoder-only joint, amplitude ≤ 15° (15 mm) and peak speed ≤ 25 % (and ≤ the speed cap) of the velocity limit (`BAD_MESSAGE`, the hint gives the shortest period); recorded while it plays. In the simulator it plays on the simulated joints. One at a time (`HW_BUSY`). Ends with an unsolicited `hw.pattern {running: false, reason, cycles_done}`: `finished`, `stopped` (STOP, `hw.pattern.stop`, a new robot), `fault`, `disconnected` |
| `hw.pattern.stop` | `{}` | `hw.pattern {running: false, reason: "stopped"}`; the joint holds. None playing: `BAD_MESSAGE` |
| `analysis.encoders` | `{recording, joint}` | `analysis.encoder_compare`: a joint with `encoder2`, recorded with `pos2` (a pattern). Δ = motor − joint, both at the joint; one least-squares fit Δ ≈ a + k·joint + c·s (s: the way the motor last moved; the samples while the motor crosses the play are left out). `gear {configured, suggested = configured × (1 + k), error_pct}`, `backlash` 2\|c\| (absent without a reversal), `drift`, `series` (`motor`, `joint`, `delta`) and `xy` (motor against joint). No `pos2`: `BAD_MESSAGE` |
| `hw.telemetry_auto` | `{device, on?: true}` | `hw.telemetry_budget {auto, hz, load, encoding}` (and `hw.device` when the rate changed): the highest rate ≤ the device's `max_telemetry_hz` that keeps the link ≤ 50 % busy for its encoding (`v0` JSON or `bin1`), channels and fields. While on, an unsolicited `hw.telemetry_budget` reports frames dropped. `on: false` keeps the rate it has |

| Server message | Payload |
|---|---|
| `hw.bench` | `{confirmed, reason?}` |
| `hw.calib.progress` | `{joint, step, fraction, message, data?}` |
| `hw.calib.result` | `{joint, step, ok, message, findings, proposed?}`. `proposed`: `{gear_ratio?, direction?, encoder_invert?, encoder2_invert?, zero_offset?, gains?, lower?, upper?, servo_park?, regenerate_sketch?}`, SI |
| `hw.profile_saved` | `{profile, joints, saved}`: `saved` in plain words, `"shoulder: gear ratio, calibrated"` |
| `hw.pattern` | `{joint, kind, running, t, cycles_done, recording?, reason?}` |
| `hw.telemetry_budget` | `{device, auto, hz, load, encoding, dropped, message?}` |
| `analysis.encoder_compare` | `{recording, joint, delta: {mean, rms, max_abs}, backlash?, drift?, gear?, series, xy?}` |

**Also in area G**, on existing messages:

- **`hw.enable {confirm_servos?}`** (rule 12). With RC servo joints, every
  enable without the exact list `{joint: park angle}` (rad, to 1e-4) is
  `CONFIRM_NEEDED` with `details: {"servos": {"elbow": 0.0}}` and the
  message *"the servo joint elbow will jump to its park angle (0°) when the
  motors are enabled"*;
  nothing is sent. The park angle is the profile's `servo.park`, else the
  mapping's zero. Servos count as homed.
- **`hw.motion {measured_only}`**: joints with no motor (encoder only) are
  configured and streamed, never enabled or moved (a move of one by more
  than 1° is `HW_NOT_READY`).
- **`hw.step_result`**: `metrics.iae` (∫|target − pos| dt), `hints` (plain
  words naming the channel's own gains) and `gains` (what the step ran with).
- **Telemetry** carries `pos2` (the joint encoder, at the joint like `pos`)
  when every channel lists it and the frame fits.
- **Profiles** (`hardware-profile/0.2`): `encoder2` (its `cpr` is sent in
  `CONFIGURE_JOINT`), `servo`, `gains` (sent with `SET_GAINS` at enable),
  `calibrated`, narrowed `limits`. Mapping a mimic joint is refused, naming
  its leader.
