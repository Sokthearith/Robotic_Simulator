# 📡 Device Protocol (backend ↔ microcontroller)

> Status: ✅ **v0 implemented on the host side** (Phase 2). The codec
> `backend/src/robotic_simulator/hardware/protocol/` (P2-T1) encodes and
> decodes every message below and checks the examples on this page.
> `DeviceClient` (P2-T4) is the host side and FakeDevice (P2-T3) the
> reference device side. ✅ Firmware: Phase 3. ✅ Over TCP too (Phase 4,
> P4-T1: the backend and FakeDevice; the firmware's TCP transport is 📋 P4-T4). The framing is
> [ADR-0007](adr/0007-device-protocol-v0-framing.md) (Accepted). Message
> semantics are independent of the encoding, so a binary v1 can be added
> without changing them.

## 1. Layers

```mermaid
flowchart LR
    A["Device client<br/>(handshake, requests, telemetry)"] --> B["Protocol codec<br/>(v0 JSON lines · v1 binary)"]
    B --> C["Transport<br/>(USB serial · TCP · CAN · RS-485)"]
    C --> D[(Microcontroller)]
```

The transport moves bytes; the codec turns bytes into messages; the client
implements behaviour. Each layer can be swapped without touching the others.

### Transports

The **same bytes** go over every transport: protocol v0 lines with their CRC,
unchanged ([ADR-0010](adr/0010-tcp-transport.md)). Only how the bytes travel
differs.

| | USB serial ✅ | TCP over Wi-Fi ✅ backend (Phase 4) |
|---|---|---|
| Who opens the link | The backend opens the port (`/dev/ttyUSB0`, `COM3`) | The **device listens** on TCP port **5757** (set in its board config); the backend connects to its address. The backend still listens on `127.0.0.1` only |
| How you find the device | `hw.ports.list` lists the serial ports | You type its name or IP address (and the port, if not 5757). mDNS discovery is a follow-up |
| ACK timeout (§5) | 100 ms | 300 ms |
| How many hosts | One: the port is opened exclusively | **One client at a time.** A second connection gets one line, `# busy`, and is closed. The backend shows "another computer is connected to this device" (`HW_BUSY`) |
| The link goes away | Cable pulled | Connection closed or lost. Either way the device just stops hearing the host: the **watchdog** stops every enabled channel and latches `WATCHDOG` (§5), exactly as over serial. The device then closes that connection and accepts the next client |
| Who can connect | Whoever holds the cable | **Anyone on the network**: there is no password in v0. Use it only on a network you trust ([SAFETY.md](SAFETY.md#4-network-devices-wi-fi)) |

TCP already checks its data, but the CRC stays: it also catches bugs in the
firmware's buffers. `# busy` is a debug line (§2), so a host that doesn't
know the convention still ignores it and just sees the connection close.
Try it without a board:
`python -m robotic_simulator.hardware.devices.fake --tcp 5757` (FakeDevice,
listening on `127.0.0.1:5757`).

## 2. v0 framing: JSON line + CRC

```
{"v":0,"s":17,"t":"SET_POSITION","ch":0,"pos":1.5708}*73F9\n
└──────────────────── JSON payload ──────────────────┘ └CRC┘
```

- **Payload:** compact JSON, ASCII, at most **512 bytes** per line.
- `*` followed by **CRC-16/CCITT-FALSE** (poly 0x1021, init 0xFFFF) over the
  payload bytes, as 4 uppercase hex digits, then `\n`.
- A line with a bad CRC is dropped and counted. The sender relies on its
  timeout and retries.
- Lines starting with `#` are **debug logs** from the device. They are shown
  in the backend log and never parsed as messages. One has a meaning for
  the host: `# busy`, sent by a network device to a second client just
  before it closes the connection (§1, Transports).
- **Receiving:** a `\r`
  before the `\n` is accepted (Arduino `println`). CRC digits must be
  uppercase, so even a flipped case bit is caught. Unknown fields,
  duplicate keys, `NaN` and infinity are rejected, and so are wrong JSON
  types: `"pos":"1.5"`, `"ch":true` and `"v":0.0` are errors (an integer is
  fine where a number is expected). Every dropped line is
  counted by reason (`framing`, `too_long`, `encoding`, `crc`, `json`,
  `version`, `unknown_type`, `invalid`).

### Common fields

| Field | Meaning |
|---|---|
| `v` | Protocol major version (`0`) |
| `s` | Sequence number, 0–65535, wrapping. One counter per sender. |
| `t` | Message type |
| `re` | In replies: the `s` being answered |
| `ch` | Channel index (actuator + feedback), when relevant |

**Units on the wire are actuator SI:** rad (or m for linear actuators) at the
**actuator output**, rad/s, A, s. The firmware never knows robot geometry.
The backend's mapping converts joint values to actuator values
([HARDWARE_ABSTRACTION.md §4](HARDWARE_ABSTRACTION.md#4-joint--channel-mapping-backend)).

## 3. Messages

### Host → device

| Type | Fields | Reply |
|---|---|---|
| `HELLO` | `host`, `protocols: [0]` | `HELLO_ACK` |
| `GET_CAPABILITIES` | — | `CAPABILITIES` |
| `GET_STATUS` | — | `STATUS` |
| `CONFIGURE_JOINT` | `ch`, `motor: {...}`, `encoder: {...}`, `limits: {min, max, vel, acc}`, `pid?: {kp, ki, kd, i_max}`, `stop_mode` | `ACK` / `NACK`. `pid` sets every gain it names (`i_max` omitted: no bound); without `pid` the channel keeps the gains it has (its defaults, or the last `pid` or `SET_GAINS`) |
| `ENABLE` / `DISABLE` | `ch?` (all if omitted) | `ACK` / `NACK` |
| `SET_POSITION` | `ch`, `pos`, `vel_max?`, `ack?` | `ACK`, unless `ack: false` (see §5) |
| `SET_VELOCITY` | `ch`, `vel`, `ack?` | `ACK`, unless `ack: false` |
| `GET_FEEDBACK` | `ch?` | `FEEDBACK` |
| `SET_TELEMETRY` | `rate_hz` (0 = off), `fields: ["pos","vel","cur","err","out"]` | `ACK` |
| `HEARTBEAT` | — | none (resets the watchdog) |
| `STOP` | `ch?`, `mode: "decel" \| "hold" \| "disable"` | `ACK` (always processed first) |
| `CLEAR_FAULT` | `ch?` | `ACK` / `NACK` |
| `SET_ZERO` | `ch`, `pos` | `ACK`: sets the current encoder reading to `pos` |
| `SET_GAINS` | `ch`, `gains: {name: value, …}` (at least one) | `ACK` / `NACK`. Changes the channel's controller gains, **enabled or not**. Only on a device whose `features` lists `pid_tuning`; only names from the channel's `gains` (§4); every value finite and ≥ 0, else `NACK INVALID`. Names not sent keep their value. It never moves the target, resets the trajectory or clears a fault; the integrator is kept, clamped to the new `i_max`. `CONFIGURE_JOINT`'s `pid` stays the gains used at enable. Phase 5, [ADR-0011](adr/0011-live-gain-tuning.md); 📋 FakeDevice P5-T4, firmware P5-T9 |

### Device → host

| Type | Fields |
|---|---|
| `HELLO_ACK` | `device`, `board`, `fw`, `protocol`, `uid`, `channels`, `encodings: ["json0"]` |
| `CAPABILITIES` | See §4; `more?` when it continues on another line |
| `STATUS` | `state: "idle" \| "enabled" \| "fault" \| "estop"`, `channels: [{enabled, fault?, homed}]`, `uptime_ms`, `vbus?` |
| `ACK` / `NACK` | `re`; NACK adds `code`, `msg` |
| `FEEDBACK` | `ch`, `pos`, `vel`, `cur?`, `t_us`; `re` when it answers `GET_FEEDBACK` |
| `TELEMETRY` | `t_us`, `d: [[pos, vel, …], …]`, one row per channel in `SET_TELEMETRY` field order |
| `FAULT` | `ch?`, `code`, `msg`. Sent immediately and unsolicited |

## 4. Capabilities example

```json
{"v":0,"s":2,"re":2,"t":"CAPABILITIES",
 "channels":[
   {"ch":0,"motor":["stepper_closed_loop"],"encoder":["quadrature","as5047_spi"],
    "control":["position","velocity"],"telemetry":["pos","vel","err","out"],
    "max_rate_hz":1000}
 ],
 "watchdog_ms":250,"max_telemetry_hz":500,
 "features":["set_zero","pid_tuning","step_test"]}
```

The frontend builds its UI from capabilities. For example, the current graph
is only offered if `"cur"` appears in `telemetry`.

**`gains`** (optional, Phase 5, [ADR-0011](adr/0011-live-gain-tuning.md)): the
names `SET_GAINS` takes for that channel, after `max_rate_hz`:
`..."max_rate_hz":1000,"gains":["kp","ki","kd","i_max"]}` for a PID
channel; a channel whose loop runs in a drive lists the drive's own names (an ODrive: `["pos_gain","vel_gain","vel_integrator_gain"]`,
[ADR-0014](adr/0014-odrive-can-channel.md)). Absent: its gains can't be changed
while it runs. `features` lists `pid_tuning` when at least one channel has
`gains`. A host that doesn't know the field ignores it.

**More channels than fit in one line**
([ADR-0009](adr/0009-capabilities-across-lines.md)): a 512-byte line holds
about two channels like the one above. A bigger board answers one
`GET_CAPABILITIES` with several `CAPABILITIES` lines:
- all with the same `re`, each with its own `s`;
- each with some of the channels, in order, and the same `watchdog_ms`,
  `max_telemetry_hz` and `features`;
- `"more": true` on every line but the last.

The host appends the `channels` lists until a line without `more` and, as
`HELLO_ACK` gives the channel count, until it has every channel. If a line is
lost, the host retries `GET_CAPABILITIES` (same `s`) and merges the second
answer into the first; a channel that arrives twice is kept once. A board
whose capabilities fit in one line sends one line without `more`. In the
backend, `split_capabilities` and `CapabilitiesCollector`
(`hardware/protocol/capabilities.py`) do this.

## 5. Reliability rules

| Rule | Value (default) |
|---|---|
| ACK timeout | 100 ms over serial, 300 ms over Wi-Fi. For a multi-line `CAPABILITIES` it restarts with each line |
| Retries | 2, only for idempotent messages (`CONFIGURE_JOINT`, `SET_*` including `SET_GAINS`, `GET_*`, `STOP`) |
| Streaming setpoints | `SET_POSITION` at 50–200 Hz may run with `ack: false`. Loss is detected through telemetry. |
| Watchdog | Armed by the first valid message. No valid message (a `HEARTBEAT` counts) within `watchdog_ms` → each enabled channel performs its `stop_mode` and latches `WATCHDOG` (§6), the device reports `FAULT WATCHDOG` **once** and turns telemetry off. The next valid message re-arms the watchdog; motion needs `CLEAR_FAULT` and `ENABLE` |
| Heartbeat | The host sends one every `watchdog_ms / 3` when no other traffic |
| STOP priority | The device processes `STOP` before any queued message. Motion messages for the stopped channels (`SET_POSITION`, `SET_VELOCITY`, `ENABLE`) that were queued before it are discarded and answered `NACK STOPPED`, since carrying them out would restart the motion |
| Version mismatch | The device replies `NACK UNSUPPORTED_VERSION` to unknown `v`; the host disconnects with a clear message |
| New session | `HELLO` turns telemetry off, so every session starts clean |
| No reply | A line with a bad CRC or bad framing gets no reply: the host's timeout and retry handle it. A message sent with `ack: false` gets neither `ACK` nor `NACK` |
| Line size | `STATUS` and `TELEMETRY` must fit one line, which limits a device to about 7 channels with every telemetry field; `CAPABILITIES` may use several lines (§4) |

## 6. Fault codes

| Code | Meaning | Device action |
|---|---|---|
| `WATCHDOG` | Link silent too long | stop_mode on each enabled channel, latch (SAFETY.md rules 1 and 4: a lost link must not resume motion by itself) |
| `LIMIT` | Position or velocity outside configured limits | decel stop, latch |
| `FOLLOWING_ERROR` | Tracking error above threshold (stall or collision) | disable, latch |
| `ENCODER` | Encoder lost, implausible jump, or magnet missing | disable, latch |
| `OVERCURRENT` / `OVERTEMP` / `UNDERVOLTAGE` | Driver protection | disable, latch |
| `ESTOP` | Hardware E-stop input active | disable all, latch until released + `CLEAR_FAULT` |
| `CONFIG` | Invalid configuration | NACK, stay disabled |
| `DRIVER` | The motor driver reports an error, or stopped answering (a drive with its own loop, such as an ODrive over CAN: an axis error in its heartbeat, or no heartbeat for 500 ms while enabled). Phase 5, [ADR-0014](adr/0014-odrive-can-channel.md) | disable, latch |

"Latch" means the fault stays until the host sends `CLEAR_FAULT`, and
motion needs `ENABLE` again. While a fault is latched, motion is refused with
`NACK` and the fault's code.

**The first fault wins.** A channel keeps the first latched code until
`CLEAR_FAULT`. Later faults on that channel are still reported (each sends its
own `FAULT`) and still act (a later `ENCODER` still disables a channel that
latched `LIMIT`), but they don't replace the code: `GET_STATUS` and the `NACK`s
keep showing the first one.

**Motion limits.** A `SET_POSITION` target outside `limits.min .. limits.max`,
or a `SET_VELOCITY` speed over `limits.vel`, is refused with `NACK LIMIT`
(nothing moves). The value is compared exactly as it was sent, against the
limits exactly as `CONFIGURE_JOINT` sent them: a value *at* the limit is
accepted, anything past it (even `6.0000001` against `6`) is refused. A device
that stores numbers as 32-bit floats must compare before it rounds.

**Motion profile.** A `SET_POSITION` move runs as a trapezoid: accelerate at
`limits.acc`, cruise at `min(vel_max, limits.vel)`, decelerate to stop on the
target (a triangle for short moves). The firmware library and FakeDevice both
do this, and the backend relies on it to synchronize a multi-joint move so
every joint arrives together (P4-H1). A board that uses another profile
(S-curves) arrives at other times, and its path bends differently.

### NACK codes

A `NACK` carries one of the fault codes above, or one of these:

| Code | When |
|---|---|
| `UNSUPPORTED_VERSION` | `v` isn't 0, or `HELLO` doesn't list protocol 0 (§5) |
| `UNKNOWN_TYPE` | `t` isn't a host→device message |
| `INVALID` | Right type, wrong or missing fields (§2 receiving rules) |
| `NOT_ENABLED` | Motion on a disabled channel, including after `CLEAR_FAULT` and before `ENABLE` |
| `STOPPED` | A queued motion message discarded by `STOP` (§5) |
| `CONFIG` | Also: a channel that doesn't exist, a telemetry rate above `max_telemetry_hz`, `CONFIGURE_JOINT` on an enabled channel, or something the device doesn't advertise in `CAPABILITIES` (a feature, a control mode, a motor or encoder type, a telemetry field) |

`UNKNOWN_TYPE`, `INVALID` and `UNSUPPORTED_VERSION` need the line's `s` for
`re`; when `s` can't be read, there is no reply.

FakeDevice (`hardware/devices/fake.py`) implements all of this and is the
reference. The firmware (`firmware/`) implements it too; the shared device
conformance suite (`backend/tests/device_conformance.py`) runs against both.

## 7. Example session

```
→ {"v":0,"s":1,"t":"HELLO","host":"robotic_simulator 0.2","protocols":[0]}*70AB
← {"v":0,"s":1,"re":1,"t":"HELLO_ACK","device":"esp32-stepper","board":"custom-pcb-r1","fw":"0.3.1","protocol":0,"uid":"A4CF12","channels":1,"encodings":["json0"]}*BB0C
→ {"v":0,"s":2,"t":"GET_CAPABILITIES"}*A384
← {"v":0,"s":2,"re":2,"t":"CAPABILITIES", ...}*...
→ {"v":0,"s":3,"t":"CONFIGURE_JOINT","ch":0,"motor":{"type":"stepper_closed_loop","steps_per_rev":200,"microsteps":16},"encoder":{"type":"as5047_spi","cpr":16384},"limits":{"min":-6.28,"max":6.28,"vel":12.0,"acc":60.0},"stop_mode":"decel"}*103C
← {"v":0,"s":3,"re":3,"t":"ACK"}*7122
→ {"v":0,"s":4,"t":"SET_TELEMETRY","rate_hz":100,"fields":["pos","vel","err"]}*89F0
→ {"v":0,"s":5,"t":"ENABLE"}*E140
→ {"v":0,"s":6,"t":"SET_POSITION","ch":0,"pos":1.5708}*CEED
← {"v":0,"s":9,"t":"TELEMETRY","t_us":1203400,"d":[[1.2011,3.95,0.37]]}*263B
```

The CRCs are real: `backend/tests/test_protocol_json0.py` decodes every
complete line on this page. The `CAPABILITIES` line is shortened; §4 has a
full one.

## 8. v1 binary (🔮 future)

The same messages, encoded as **COBS** frames: `[ver][type][seq][payload…][CRC-16]`,
with the payload in CBOR or fixed structs per message type. It's negotiated
through `encodings` in `HELLO_ACK`. Required for 8-bit boards and for
telemetry above ~300 Hz × 6 channels.
