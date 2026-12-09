# 📡 Device Protocol (backend ↔ microcontroller)

> Status: ✅ **v0 implemented on the host side** (Phase 2). The codec
> `backend/src/robotic_simulator/hardware/protocol/` (P2-T1) encodes and
> decodes every message below and checks the examples on this page.
> `DeviceClient` (P2-T4) is the host side and FakeDevice (P2-T3) the
> reference device side. ✅ Firmware: Phase 3. ✅ Over TCP too (Phase 4,
> P4-T1: the backend and FakeDevice; P4-T4: the firmware's PC build). The framing is
> [ADR-0007](adr/0007-device-protocol-v0-framing.md) (Accepted). Message
> semantics are independent of the encoding.
> ✅ **Binary v1 (`bin1`) on the host side** (Phase 6, P6-T12,
> [ADR-0020](adr/0020-binary-protocol-v1.md)): the codec (`bin1.py`,
> `cobs.py`), `SET_ENCODING`, FakeDevice and `DeviceClient` speak it, and the
> conformance suite passes in both encodings (§8). ✅ Firmware: P6-T13
> (`ROBOSIM_BIN1`, on by default), tested on the PC: native tests against
> the shared vectors and the conformance suite on `native_device`, over pty
> and TCP. 🟡 On a real board: bench test HT-22.
> ✅ **Phase 7 additions** (§9, all optional and additive: a Phase 6 device
> and host keep working): a joint encoder per channel (`encoder2`,
> `pid_source`, telemetry `pos2`), the motor types `rc_servo` and `none`
> (`NACK NO_MOTOR`), `GET_GAINS` → `GAINS` and the bounded `TEST_MOVE` →
> `TEST_MOVE_DONE`. Host codec, `DeviceClient`, FakeDevice and the firmware
> library, tested on the PC (the `p7.*` conformance checks on FakeDevice and
> `native_device`, v0 and bin1). 🟡 On a real board: bench tests HT-30, HT-31,
> HT-34, HT-35.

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
unchanged ([ADR-0010](adr/0010-tcp-transport.md)), or `bin1` frames once a
link has switched (§8). Only how the bytes travel differs.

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
| `CONFIGURE_JOINT` | `ch`, `motor: {...}`, `encoder: {...}`, `limits: {min, max, vel, acc}`, `pid?: {kp, ki, kd, i_max}`, `stop_mode`; Phase 7 (§9): `encoder2?: {type, ratio?, invert?}`, `pid_source?: "motor" \| "joint"`, `test_move_max?` | `ACK` / `NACK`. `pid` sets every gain it names (`i_max` omitted: no bound); without `pid` the channel keeps the gains it has (its defaults, or the last `pid` or `SET_GAINS`) |
| `ENABLE` / `DISABLE` | `ch?` (all if omitted) | `ACK` / `NACK`. `ENABLE` is all or nothing: a latched fault on any of the channels → `NACK` with that fault's code; a channel whose driver isn't ready refuses it too and nothing is enabled. The ODrive channel ([ADR-0014](adr/0014-odrive-can-channel.md)): `NACK DRIVER` (and `DRIVER` latched) when the drive sent no heartbeat in the last 500 ms or reports an axis error; `NACK CONFIG` while the board's current limit isn't set (`kCurrentLimitA` 0); `NACK NOT_ENABLED` while a `Clear_Errors` waits for the drive to confirm it. The `msg` says which |
| `SET_POSITION` | `ch`, `pos`, `vel_max?`, `ack?` | `ACK`, unless `ack: false` (see §5) |
| `SET_VELOCITY` | `ch`, `vel`, `ack?` | `ACK`, unless `ack: false` |
| `GET_FEEDBACK` | `ch?` | `FEEDBACK` |
| `SET_TELEMETRY` | `rate_hz` (0 = off), `fields: ["pos","vel","cur","err","out"]`, and `"pos2"` on a channel that lists it (Phase 7, §9) | `ACK` |
| `HEARTBEAT` | — | none (resets the watchdog) |
| `STOP` | `ch?`, `mode: "decel" \| "hold" \| "disable"` | `ACK` (always processed first) |
| `CLEAR_FAULT` | `ch?` | `ACK` / `NACK` |
| `SET_ZERO` | `ch`, `pos` | `ACK`: sets the current encoder reading to `pos` |
| `SET_ENCODING` | `encoding: "bin1" \| "json0"` | `ACK` / `NACK`, **sent in the encoding in use**; after the `ACK` both sides use the new encoding (§8). Only to a device whose `HELLO_ACK` lists it in `encodings`; anything else is `NACK CONFIG`, and a device that predates it answers `NACK UNKNOWN_TYPE`: either way the link stays as it was. Never retried. Phase 6, [ADR-0020](adr/0020-binary-protocol-v1.md); ✅ FakeDevice and `DeviceClient` (P6-T12), ✅ firmware (P6-T13; 🟡 real board: HT-22) |
| `GET_GAINS` | `ch` | `GAINS`, or `NACK`: `INVALID` on a channel without `gains`, `CONFIG` for a channel that doesn't exist. Only on a device whose `features` lists `get_gains` (else `NACK UNKNOWN_TYPE`). Phase 7, [ADR-0027](adr/0027-settings-saved-to-the-profile.md), §9 |
| `TEST_MOVE` | `ch`, `travel` (signed, ≠ 0), `duty` (0 < duty ≤ 0.3), `timeout_ms` (1 … 2000) | `ACK` when it starts, then one `TEST_MOVE_DONE`; or `NACK`. An open-loop move of a **disabled** channel, bounded on the device. Only with `test_move` in `features`. Never retried. Phase 7, [ADR-0029](adr/0029-calibration-moves-and-automatic-tuning.md), §9 |
| `SET_GAINS` | `ch`, `gains: {name: value, …}` (at least one) | `ACK` / `NACK`. Changes the channel's controller gains, **enabled or not**. Only on a device whose `features` lists `pid_tuning`; only names from the channel's `gains` (§4); every value finite and ≥ 0, else `NACK INVALID`. Names not sent keep their value. Exception, the ODrive channel ([ADR-0014](adr/0014-odrive-can-channel.md)): `vel_gain` and `vel_integrator_gain` travel in one CAN frame, so until the firmware knows both (named once, or the board's `kGainsMatchDrive`), naming only one is `NACK INVALID` with that reason. It never moves the target, resets the trajectory or clears a fault; the integrator is kept, clamped to the new `i_max`. `CONFIGURE_JOINT`'s `pid` stays the gains used at enable. Phase 5, [ADR-0011](adr/0011-live-gain-tuning.md); ✅ FakeDevice (P5-T4, `plant=True`) and the firmware library (P5-T9, a board opts in per channel with `ChannelInfo.gains`) |

### Device → host

| Type | Fields |
|---|---|
| `HELLO_ACK` | `device`, `board`, `fw`, `protocol`, `uid`, `channels`, `encodings`: `["json0"]`, or `["json0", "bin1"]` for a device that speaks binary v1 (§8) |
| `CAPABILITIES` | See §4; `more?` when it continues on another line |
| `STATUS` | `state: "idle" \| "enabled" \| "fault" \| "estop"`, `channels: [{enabled, fault?, homed}]`, `uptime_ms`, `vbus?` |
| `ACK` / `NACK` | `re`; NACK adds `code`, `msg` |
| `FEEDBACK` | `ch`, `pos`, `vel`, `cur?`, `t_us`; `re` when it answers `GET_FEEDBACK` |
| `TELEMETRY` | `t_us`, `d: [[pos, vel, …], …]`, one row per channel in `SET_TELEMETRY` field order |
| `FAULT` | `ch?`, `code`, `msg`. Sent immediately and unsolicited |
| `GAINS` | `re`, `ch`, `gains: {name: value, …}`: the answer to `GET_GAINS` (Phase 7, §9) |
| `TEST_MOVE_DONE` | `ch`, `end: "travel" \| "timeout" \| "stopped"`, `moved`, `moved2?`, `ms`. Sent once, unsolicited, when a `TEST_MOVE` ends (Phase 7, §9) |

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

**`encoder2`** (optional, Phase 7, [ADR-0025](adr/0025-dual-encoders-per-joint.md)):
the types a second, joint-side encoder on this channel may be, after `gains`:
`..."encoder2":["quadrature","as5047_spi","as5600"]}`. Absent: no second
encoder. `features` lists `dual_encoder` when at least one channel has
`encoder2`, and such a channel lists `pos2` in `telemetry`. Phase 7's motor
types `rc_servo` and `none` and encoder type `commanded` appear in `motor`
and `encoder` like any other (§9); a channel with motor `none` has
`control: []`.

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
| Retries | 2, only for idempotent messages (`CONFIGURE_JOINT`, `SET_*` including `SET_GAINS` but not `SET_ENCODING`, `GET_*` including `GET_GAINS`, `STOP`). Never `TEST_MOVE` |
| Streaming setpoints | `SET_POSITION` at 50–200 Hz may run with `ack: false`. Loss is detected through telemetry. |
| Watchdog | Armed by the first valid message. No valid message (a `HEARTBEAT` counts) within `watchdog_ms` → each enabled channel performs its `stop_mode` and latches `WATCHDOG` (§6), the device reports `FAULT WATCHDOG` **once** and turns telemetry off. The next valid message re-arms the watchdog; motion needs `CLEAR_FAULT` and `ENABLE` |
| Heartbeat | The host sends one every `watchdog_ms / 3` when no other traffic |
| STOP priority | The device processes `STOP` before any queued message. Motion messages for the stopped channels (`SET_POSITION`, `SET_VELOCITY`, `ENABLE`, `TEST_MOVE`) that were queued before it are discarded and answered `NACK STOPPED`, since carrying them out would restart the motion |
| Version mismatch | The device replies `NACK UNSUPPORTED_VERSION` to unknown `v`; the host disconnects with a clear message |
| New session | `HELLO` turns telemetry off, so every session starts clean |
| Encoding | Every session starts in v0. The host may switch to `bin1` with `SET_ENCODING` (§8). The device goes back to v0 on reset, on a new TCP connection and when its watchdog fires (after its `FAULT WATCHDOG`, sent in `bin1`); a host that gets no answer to `SET_ENCODING` stays on v0. `STOP`, the watchdog and every rule on this page are the same in both encodings |
| No reply | A line with a bad CRC or bad framing gets no reply: the host's timeout and retry handle it. A message sent with `ack: false` gets neither `ACK` nor `NACK` |
| Line size | `STATUS` and `TELEMETRY` must fit one line, which limits a device to about 7 channels with every telemetry field (Phase 7's `pos2` is a sixth: in v0 FakeDevice answers `NACK CONFIG` to a `SET_TELEMETRY` whose rows wouldn't fit; ask for fewer fields, or use `bin1`); `CAPABILITIES` may use several lines (§4), split the same way in `bin1` (one frame per line) |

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
| `NOT_ENABLED` | Motion on a disabled channel, including after `CLEAR_FAULT` and before `ENABLE`. Also `ENABLE` on a channel whose driver isn't ready yet but will be shortly (the ODrive channel: a `Clear_Errors` the drive hasn't confirmed) |
| `STOPPED` | A queued motion message discarded by `STOP` (§5) |
| `NO_MOTOR` | Phase 7: `ENABLE` (naming the channel), `SET_POSITION`, `SET_VELOCITY` or `TEST_MOVE` on an encoder-only channel (motor `none`, §9) |
| `NOT_SUPPORTED` | Phase 7: the channel can't do what was asked: `TEST_MOVE` on an RC servo or an ODrive, `pid_source: "joint"` on a servo or an ODrive |
| `CONFIG` | Also: a channel that doesn't exist, a telemetry rate above `max_telemetry_hz`, `CONFIGURE_JOINT` on an enabled channel, something the device doesn't advertise in `CAPABILITIES` (a feature, a control mode, a motor or encoder type, a telemetry field), or `ENABLE` on a channel the board isn't configured for (the ODrive channel: its current limit, `kCurrentLimitA`, isn't set) |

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

## 8. Binary protocol v1 (`bin1`) and the bandwidth

> ✅ Host side (Phase 6, P6-T12): `hardware/protocol/bin1.py` and `cobs.py`,
> FakeDevice, `DeviceClient`, the conformance tool (`--encoding bin1`).
> ✅ Firmware (P6-T13): `RoboSimDevice/src/protocol/` (`cobs`, `bin1`),
> compiled in when `ROBOSIM_BIN1` is 1 (the default in every env); tested
> with the native tests and the conformance suite on `native_device`.
> 🟡 On a real board: HT-22. Design: [ADR-0020](adr/0020-binary-protocol-v1.md)
> (with its amendments of 2026-12-08).

**Why.** v0 can't stream 500 Hz × 2 channels × `pos`, `vel`, `err` in half
of a 921,600 baud link (73 %, the tables below). `bin1` does it in 22 %.
**The messages don't change:** the same types, fields, units, sequence
numbers, `ACK`/`NACK`, faults, `STOP` and watchdog as §3-6. Only the bytes on
the wire do, and the browser never sees them.

### Frames

```
COBS( [ver = 1][type u8][s u16][payload …][CRC-16 u16] ) 0x00
```

- **Little-endian.** `ver` is the frame format (1), not the protocol version:
  every message keeps `v: 0`. `s` is the sequence number of §2.
- **CRC:** v0's CRC-16/CCITT-FALSE over `ver` to the end of the payload.
- **At most 512 bytes** before COBS (header, payload and CRC), as in v0.
- **COBS** (Consistent Overhead Byte Stuffing) removes every `0x00` from the
  frame, adding 1 byte plus 1 per 254 bytes without a zero; a `0x00` ends the
  frame. Data that ends with a full run of 254 non-zero bytes ends with that
  run (no code byte after it), as in the usual C implementations.
- **No debug lines** in `bin1`: a device keeps its `#` lines for v0.

### Type ids

Host → device below `0x80`, device → host from `0x81`. **Fast** messages
have a fixed layout; every other message carries **its v0 JSON object
without `v`, `s` and `t`** (they are in the header), e.g. `NACK` as
`{"re":10,"code":"LIMIT","msg":""}` and `GET_STATUS` as `{}`.

| Id | Type | | Id | Type | |
|---|---|---|---|---|---|
| `0x01` | `HELLO` | JSON | `0x81` | `HELLO_ACK` | JSON |
| `0x02` | `GET_CAPABILITIES` | JSON | `0x82` | `CAPABILITIES` | JSON |
| `0x03` | `GET_STATUS` | JSON | `0x83` | `STATUS` | JSON |
| `0x04` | `CONFIGURE_JOINT` | JSON | `0x84` | `ACK` | **fast** |
| `0x05` | `ENABLE` | JSON | `0x85` | `NACK` | JSON |
| `0x06` | `DISABLE` | JSON | `0x86` | `FEEDBACK` | JSON |
| `0x07` | `SET_POSITION` | **fast** | `0x87` | `TELEMETRY` | **fast** |
| `0x08` | `SET_VELOCITY` | **fast** | `0x88` | `FAULT` | JSON |
| `0x09` | `GET_FEEDBACK` | JSON | | | |
| `0x0A` | `SET_TELEMETRY` | JSON | | | |
| `0x0B` | `HEARTBEAT` | **fast** | | | |
| `0x0C` | `STOP` | **fast** | | | |
| `0x0D` | `CLEAR_FAULT` | JSON | | | |
| `0x0E` | `SET_ZERO` | JSON | | | |
| `0x0F` | `SET_GAINS` | JSON | | | |
| `0x10` | `SET_ENCODING` | JSON | `0x89` | `GAINS` | JSON |
| `0x11` | `GET_GAINS` | JSON | `0x8A` | `TEST_MOVE_DONE` | JSON |
| `0x12` | `TEST_MOVE` | JSON | | | |

### Fast layouts

| Type | Payload | Bytes |
|---|---|---|
| `SET_POSITION` | `ch u8`, `flags u8`, `pos f64`, `vel_max f64` (0 when not given) | 18 |
| `SET_VELOCITY` | `ch u8`, `flags u8`, `vel f64` | 10 |
| `HEARTBEAT` | nothing | 0 |
| `STOP` | `flags u8`, `ch u8` (0 when not given: every channel), `mode u8` (0 `decel`, 1 `hold`, 2 `disable`) | 3 |
| `ACK` | `re u16` | 2 |
| `TELEMETRY` | `t_us u64`, `n u8` (values per row), then `f32` × rows × `n`, row by row in `SET_TELEMETRY` field order | 9 + 4 × rows × `n` |

- **Flags:** `0x01` `vel_max` given (`SET_POSITION`) or `ch` given (`STOP`);
  `0x02` `ack` given and `0x04` its value, true (`SET_POSITION`,
  `SET_VELOCITY`). Any other bit set, `0x04` without `0x02`, or a value
  that isn't given but whose bytes aren't 0, is `invalid`.
- **Setpoints are float64**, so the device compares exactly what the host
  sent against the limits (§6 "Motion limits"; a float32 would round
  `6.0000001` to `6.0`). **Telemetry values are float32**: about 7
  significant digits, finer than the 6 decimals v0 sends for |value| < 10.
  A value that is beyond float32 (it would round to infinity) isn't sent,
  like `NaN` in v0. (ADR-0020 sketched every value as float32; setpoints
  became float64 for the exact limit check, at 8 bytes a setpoint.)
- **`TELEMETRY` carries its row length** (`n`), so a frame decodes on its
  own: no `SET_TELEMETRY` in flight can make it ambiguous. The number of
  rows is what the length leaves: it must be a whole number, else `length`.

Example, `HEARTBEAT` with `s` = 5 (the frame, then on the wire):

```
01 0B 05 00 70 FD
04 01 0B 05 03 70 FD 00
```

and `TELEMETRY` `s` = 9, `t_us` = 1203400, one row `[1.2011, 3.95, 0.37]`
(29 bytes; v0's line for it is 75):

```
04 01 87 09 04 C8 5C 12 01 01 01 01 10 03 A5 BD 99 3F CD CC 7C 40 A4 70 BD 3E FE DA 00
```

### Receiving

A frame is dropped and counted by reason, and gets no reply, unless the
reason says otherwise:

| Reason | When |
|---|---|
| `cobs` | Not valid COBS (a code byte that runs past the end) |
| `length` | Shorter than header + CRC (6 bytes), longer than 512, no `0x00` within 515 bytes (the stream skips to the next `0x00`), or the wrong size for a fast type |
| `crc` | Checksum mismatch |
| `version` | `ver` isn't 1: `NACK UNSUPPORTED_VERSION` with `re` = `s` |
| `unknown_type` | A type id this side doesn't take (a device message sent to a device, too): `NACK UNKNOWN_TYPE` |
| `invalid` | Right type, wrong fields: the §2 receiving rules for the JSON object (ASCII, no unknown or duplicate keys, right JSON types, and no `v`, `s` or `t`), or a fast payload with bad flags, a stop mode above 2, `NaN` or infinity: `NACK INVALID` |

A lone `0x00` (an empty frame) is ignored. **Resync:** after junk, a cut
frame or a lost byte, decoding starts again at the next `0x00`.

### Switching

```
→ (v0)   {"v":0,"s":7,"t":"SET_ENCODING","encoding":"bin1"}*0A07
← (v0)   {"v":0,"s":4,"re":7,"t":"ACK"}*46E9
→ (bin1) 00 04 01 0B 08 03 2C 8B 00        (a 0x00, then HEARTBEAT s=8)
```

1. **Every session starts in v0.** A device that speaks `bin1` lists it:
   `"encodings":["json0","bin1"]` in `HELLO_ACK`.
2. The host sends **`SET_ENCODING`** only once the device is safe, in v0:
   the backend's connect is `HELLO`, `GET_CAPABILITIES`, `STOP` (`disable`,
   [SAFETY.md](SAFETY.md) rules 1 and 5), `GET_STATUS`, `SET_TELEMETRY`, then
   `SET_ENCODING`, so the `STOP` never waits behind a `SET_ENCODING` that
   may time out. Nothing else is in flight (so no v0 reply can arrive after
   the switch); v0 `TELEMETRY` sent before the `ACK` is still read as v0.
3. The device answers **`ACK` in v0**, then reads and writes `bin1` from the
   next byte; its `bin1` decoder starts empty. On the `ACK`, the host
   switches too. Its first `bin1` write starts with an extra `0x00`, which
   ends anything the device still had in its buffer.
4. **`NACK` keeps v0.** No answer within the ACK timeout: the host stays on
   v0 too, but the device may have switched and lost the `ACK`. So the host
   stays silent for 1.5 × `watchdog_ms` (the device's watchdog returns it to
   v0) and starts again with `HELLO`: a new session, set up again from the
   `STOP` (`HELLO` turns telemetry off).
5. **Back to v0:** the device returns to v0 on reset, on a new TCP
   connection, and **when its watchdog fires**: it sends `FAULT WATCHDOG`
   in `bin1`, then a lone `\n`, and from then on reads and writes v0 (the
   `\n` gives a host's v0 decoder a clean start). A host that receives
   `FAULT WATCHDOG` in `bin1` returns to v0 too, and starts its next write
   with `\n`. A host that loses sync just stops sending: within
   `watchdog_ms` every enabled channel does its `stop_mode` (§5), the
   device is back in v0, and a v0 `HELLO` starts a new session.
6. `SET_ENCODING {"encoding":"json0"}` in `bin1` goes back the same way:
   `ACK` in `bin1`, then v0.

**Safety is the same in both encodings.** `STOP` keeps its priority, its
meaning and its `ACK`; the E-stop is reported by `FAULT ESTOP` (a JSON
frame) as in v0; the watchdog keeps its timing. A device never takes `bin1`
motion before the `ACK` of `SET_ENCODING`. Motion still passes every backend
check in [SAFETY.md](SAFETY.md) before it is encoded: the encoding sits
below the device client.

**In the backend.** `DeviceClient` uses `bin1` when the device offers it.
To keep a link in v0 for debugging (to read it in a serial monitor), set
the environment variable `ROBOTIC_SIMULATOR_BIN1=0` before starting the
backend, or give the client `bin1=False`. `DeviceClient.encoding` says which
is in use, and at debug level the log shows every message decoded, the same
in either encoding. FakeDevice speaks `bin1` by default (`--encodings json0`
makes a v0-only device). The conformance tool runs every check in either
encoding: `robotic-simulator conformance --fake --encoding bin1`.

**Test vectors.** `tools/make_protocol_vectors.py` writes
`firmware/test/vectors/protocol_vectors_bin1.h` next to the v0 header, from
the Python codec: COBS vectors; a `bin1` twin of every v0 decode vector that
is a valid message (same message, same summary) and of every v0 encode
vector; bit flips, cut frames, wrong lengths, types and versions, bad fields
and the 512/513-byte limit; and v0 lines with `SET_ENCODING`. The firmware's
`bin1` codec (P6-T13) is tested against the same bytes (`test_protocol_bin1`).

### Bandwidth

v1 went into Phase 6 because of this measurement: Phase 5's
bandwidth check (P5-T9) asked whether v0 carries
**500 Hz × 2 channels × `pos`, `vel`, `err`** in at most 50 % of a 921,600
baud serial link. It doesn't (73 %); ADR-0020's target for `bin1` is
**≤ 25 %**.

**How it is measured** (`tools/measure_bandwidth.py`; `backend/tests/test_bandwidth.py`
checks the tables against the Python codec and keeps them current):

- **Bytes per line:** a whole `TELEMETRY` line, payload + `*XXXX` + `\n`, as the
  Python codec writes it; the firmware's encoder writes the same bytes. The
  table is the **worst case**: `s` = 65535, `t_us` with 12 digits (up to
  11.5 days of uptime), and every value 10 characters (`-12.345678`). The
  device rounds telemetry to 6 decimals, so that holds for any value with
  |value| < 100 (rad, rad/s, A; `out` is within −1..1).
- **Serial:** 921,600 baud at 10 bits per byte (8N1) is 92,160 bytes/s; half of
  it is 46,080 bytes/s for telemetry, the rest for replies and headroom.
- **TCP** (a Wi-Fi board, [ADR-0010](adr/0010-tcp-transport.md)): an
  *assumed* 2 Mbit/s of usable TCP throughput, which is conservative for an
  ESP32 station; half of it, 125,000 bytes/s, with 40 bytes of IPv4 + TCP
  headers counted on every line, as if each were its own segment.
- **Bytes per frame** (`bin1`): header (4), `t_us` (8), `n` (1), 4 per value,
  CRC (2), one byte of COBS and the `0x00`, as the Python codec writes them.
  The same for any values: COBS only adds a byte per 254 bytes without a
  zero, and the biggest frame here (7 × 5) is 155 bytes.
- The device caps every rate at its `max_telemetry_hz` (500 by default), so a
  figure above that is headroom, not a rate it will send.

**Realistic values**, for comparison: `native_device` (the firmware's PC
build), streaming while every channel moves at 1–5 rad/s a few seconds after
start, sent lines 12–16 % shorter than the worst case (2 channels × 3 fields:
116 bytes at most, 112 on average; 7 × 5: 397 at most). Measured on
2026-12-08 with `tools/measure_bandwidth.py --native`. Even those don't fit:
500 Hz × 116 bytes is 58,000 bytes/s, 63 % of the link.

<!-- bandwidth-table:start (tools/measure_bandwidth.py --write) -->

**Bytes per TELEMETRY line (worst case)**

| Channels | 1 field | 2 fields | 3 fields | 4 fields | 5 fields |
|---|---|---|---|---|---|
| 1 | 78 | 89 | 100 | 111 | 122 |
| 2 | 91 | 113 | 135 | 157 | 179 |
| 3 | 104 | 137 | 170 | 203 | 236 |
| 4 | 117 | 161 | 205 | 249 | 293 |
| 5 | 130 | 185 | 240 | 295 | 350 |
| 6 | 143 | 209 | 275 | 341 | 407 |
| 7 | 156 | 233 | 310 | 387 | 464 |

**Highest rate in 50 % of 921,600 baud serial (46,080 bytes/s), Hz**

| Channels | 1 field | 2 fields | 3 fields | 4 fields | 5 fields |
|---|---|---|---|---|---|
| 1 | 590 | 517 | 460 | 415 | 377 |
| 2 | 506 | 407 | 341 | 293 | 257 |
| 3 | 443 | 336 | 271 | 226 | 195 |
| 4 | 393 | 286 | 224 | 185 | 157 |
| 5 | 354 | 249 | 192 | 156 | 131 |
| 6 | 322 | 220 | 167 | 135 | 113 |
| 7 | 295 | 197 | 148 | 119 | 99 |

**Highest rate in 50 % of a 2 Mbit/s TCP link (125,000 bytes/s, +40 bytes per line), Hz**

| Channels | 1 field | 2 fields | 3 fields | 4 fields | 5 fields |
|---|---|---|---|---|---|
| 1 | 1,059 | 968 | 892 | 827 | 771 |
| 2 | 954 | 816 | 714 | 634 | 570 |
| 3 | 868 | 706 | 595 | 514 | 452 |
| 4 | 796 | 621 | 510 | 432 | 375 |
| 5 | 735 | 555 | 446 | 373 | 320 |
| 6 | 683 | 502 | 396 | 328 | 279 |
| 7 | 637 | 457 | 357 | 292 | 248 |

**Decision 6:** 500 Hz × 2 channels × `pos`, `vel`, `err` is 135 bytes a line, 67,500 bytes/s against a budget of 46,080 bytes/s (73 % of the link); the most that fits is 341 Hz. **v0 can't carry it**, so by decision 6 binary v1 goes into the Phase 6 plan.

<!-- bandwidth-table:end -->

So on a 921,600 baud link, v0 at 500 Hz fits the 50 % budget only for one
channel with one or two fields, or two channels with one. Below that, a board can still stream: two
channels × 3 fields at up to about 340 Hz, or the full 500 Hz at about 73 % of
the link if nothing else needs it. Over TCP, with the assumption above, 500 Hz
fits up to 2 channels × 5 fields, 3 × 4 or 4 × 3.

<!-- bandwidth-table-bin1:start (tools/measure_bandwidth.py --write) -->

**bin1: bytes per TELEMETRY frame (any values)**

| Channels | 1 field | 2 fields | 3 fields | 4 fields | 5 fields |
|---|---|---|---|---|---|
| 1 | 21 | 25 | 29 | 33 | 37 |
| 2 | 25 | 33 | 41 | 49 | 57 |
| 3 | 29 | 41 | 53 | 65 | 77 |
| 4 | 33 | 49 | 65 | 81 | 97 |
| 5 | 37 | 57 | 77 | 97 | 117 |
| 6 | 41 | 65 | 89 | 113 | 137 |
| 7 | 45 | 73 | 101 | 129 | 157 |

**bin1: highest rate in 50 % of 921,600 baud serial (46,080 bytes/s), Hz**

| Channels | 1 field | 2 fields | 3 fields | 4 fields | 5 fields |
|---|---|---|---|---|---|
| 1 | 2,194 | 1,843 | 1,588 | 1,396 | 1,245 |
| 2 | 1,843 | 1,396 | 1,123 | 940 | 808 |
| 3 | 1,588 | 1,123 | 869 | 708 | 598 |
| 4 | 1,396 | 940 | 708 | 568 | 475 |
| 5 | 1,245 | 808 | 598 | 475 | 393 |
| 6 | 1,123 | 708 | 517 | 407 | 336 |
| 7 | 1,024 | 631 | 456 | 357 | 293 |

**bin1: highest rate in 50 % of a 2 Mbit/s TCP link (125,000 bytes/s, +40 bytes per frame), Hz**

| Channels | 1 field | 2 fields | 3 fields | 4 fields | 5 fields |
|---|---|---|---|---|---|
| 1 | 2,049 | 1,923 | 1,811 | 1,712 | 1,623 |
| 2 | 1,923 | 1,712 | 1,543 | 1,404 | 1,288 |
| 3 | 1,811 | 1,543 | 1,344 | 1,190 | 1,068 |
| 4 | 1,712 | 1,404 | 1,190 | 1,033 | 912 |
| 5 | 1,623 | 1,288 | 1,068 | 912 | 796 |
| 6 | 1,543 | 1,190 | 968 | 816 | 706 |
| 7 | 1,470 | 1,106 | 886 | 739 | 634 |

**Target (ADR-0020):** 500 Hz × 2 channels × `pos`, `vel`, `err` in bin1 is 41 bytes a frame, 20,500 bytes/s: 22.2 % of the link, against a target of 25 %: **met** ✅. In 50 % of the link it fits up to 1,123 Hz (v0: 341 Hz).

<!-- bandwidth-table-bin1:end -->

So in `bin1`, 500 Hz fits in half of a 921,600 baud link for up to 7 channels
× 2 fields, 6 × 3, 4 × 4 or 3 × 5; the owner's 2 joints × 3 fields could go above
1 kHz. `--native` measures the frames the firmware really sends in `bin1`
(P6-T13): `tools/measure_bandwidth.py --native PROGRAM --encoding bin1`.

## 9. Phase 7: joint encoders, servos, encoder-only channels, gains, test moves

All optional: a host sends these fields and messages only to a device that
lists the feature or the type in `CAPABILITIES`, so a Phase 6 device never
sees them. A device that lists none of them is a Phase 6 device. ✅ Host
codec, `DeviceClient`, FakeDevice and the firmware library (tested on the PC);
🟡 real boards: HT-30, HT-31, HT-34, HT-35.

### A joint encoder (`encoder2`, `pid_source`, `pos2`) — [ADR-0025](adr/0025-dual-encoders-per-joint.md)

```
→ {"v":0,"s":20,"t":"CONFIGURE_JOINT","ch":0,"motor":{"type":"stepper_closed_loop"},"encoder":{"type":"as5047_spi"},"limits":{"min":-2.0,"max":2.0,"vel":4.0,"acc":20.0},"stop_mode":"decel","encoder2":{"type":"as5600","ratio":5.0},"pid_source":"motor","test_move_max":0.26}*B75D
→ {"v":0,"s":21,"t":"SET_TELEMETRY","rate_hz":100,"fields":["pos","pos2"]}*9F89
```

- `encoder2: {type, ratio?, invert?}`: `type` from the channel's `encoder2`
  list; `ratio` (default 1, a finite number other than 0) is **channel
  units per joint-encoder unit**, so with the right gear ratio `pos2` reads
  like `pos`; `invert: true` flips its sign. Anything else is `NACK CONFIG`
  (FakeDevice also takes `cpr`).
- `pid_source`: the encoder the PID and the following-error check follow,
  `motor` when absent. `joint` without `encoder2` is `NACK CONFIG`; on a
  servo or an ODrive `NACK NOT_SUPPORTED`.
- `pos` is always the followed encoder, `pos2` the other one; without
  `encoder2`, `pos2` = `pos`. Both in channel units. `pos2` is a telemetry
  field only (not in `FEEDBACK`); in `bin1` it is one more value per row, no
  new layout. `SET_ZERO` makes both read `pos`.
- Sent to a device without `dual_encoder`: `NACK CONFIG` (a firmware built
  without `ROBOSIM_DUAL_ENCODER`, the Arduino Mega, may answer `INVALID`).

### RC servo and encoder-only channels — [ADR-0026](adr/0026-rc-servo-and-encoder-only-channels.md)

```
→ {"v":0,"s":25,"t":"CONFIGURE_JOINT","ch":3,"motor":{"type":"rc_servo","min_us":1000,"max_us":2000,"range":1.5708,"park":0.0},"encoder":{"type":"commanded"},"limits":{"min":-0.7854,"max":0.7854,"vel":3.0,"acc":20.0},"stop_mode":"decel"}*A475
→ {"v":0,"s":24,"t":"ENABLE","ch":2}*B447
← {"v":0,"s":43,"re":24,"t":"NACK","code":"NO_MOTOR","msg":"channel 2 has no motor (encoder only)"}*8A1B
```

- **`rc_servo`** with encoder `commanded`: settings `min_us` < `max_us`
  (integers, µs), `range` (rad, the travel from `min_us` to `max_us`) and
  `park` (rad, within ±`range`/2; position 0 is the middle pulse). No pulses
  while disabled; `ENABLE` starts them at `park`. The device still runs the
  trajectory (speed and acceleration limits) and hands its setpoint to the
  servo; `pos` is the commanded angle, not a measurement. With an `encoder2`
  the following error is checked against `pos2`. `TEST_MOVE` is
  `NOT_SUPPORTED`.
- **`none`** (encoder only): the channel measures and nothing else.
  `ENABLE` naming it, `SET_POSITION`, `SET_VELOCITY` and `TEST_MOVE` are
  `NACK NO_MOTOR`; `ENABLE` without `ch` enables the channels that have a
  motor and leaves it out. Telemetry fields it doesn't list read 0.

### `GET_GAINS` — [ADR-0027](adr/0027-settings-saved-to-the-profile.md)

```
→ {"v":0,"s":22,"t":"GET_GAINS","ch":0}*352C
← {"v":0,"s":40,"re":22,"t":"GAINS","ch":0,"gains":{"kp":20.0,"ki":0.0,"kd":0.0}}*F2B0
```

The gains the channel runs with now, by the names of its `gains`
capability. A gain without a finite value (an unbounded `i_max`) is left
out. An ODrive channel answers the gains the board last sent the drive.
`DeviceClient.get_gains(ch)` stores them in `client.gains[ch]`.

### `TEST_MOVE` — [ADR-0029](adr/0029-calibration-moves-and-automatic-tuning.md)

```
→ {"v":0,"s":23,"t":"TEST_MOVE","ch":0,"travel":0.26,"duty":0.2,"timeout_ms":1500}*8F55
← {"v":0,"s":41,"re":23,"t":"ACK"}*3233
← {"v":0,"s":42,"t":"TEST_MOVE_DONE","ch":0,"end":"travel","moved":0.2612,"moved2":-0.0518,"ms":640}*A63A
```

A short open-loop move to find which way a motor and its encoders turn
(calibration). **The device bounds it, not the host** (SAFETY.md):

| Rule | |
|---|---|
| Only on a disabled channel | `NACK CONFIG` when enabled, or a test move already runs on it |
| `test_move_max` | from `CONFIGURE_JOINT`; none configured: `NACK CONFIG`; `\|travel\|` above it: `NACK LIMIT` |
| `duty` ≤ 0.3, `timeout_ms` ≤ 2000 | part of the message: anything else is dropped as `INVALID` |
| Not on a latched fault or the E-stop | `NACK` with the fault's code, `NACK ESTOP` |
| Not on a servo or an ODrive / without a motor | `NACK NOT_SUPPORTED` / `NACK NO_MOTOR` |

While it runs the channel drives at `duty` × full output (a stepper:
`duty` × `limits.vel`) in the direction of `travel`, with no position loop,
and `STATUS` shows it enabled. It ends at the first of: either encoder moved
`|travel|` (`end: "travel"`), `timeout_ms` (`"timeout"`), or `STOP` of any
mode, `DISABLE`, a fault, the E-stop or the watchdog (`"stopped"`). Then the
motor is off, the channel disabled, and the device sends `TEST_MOVE_DONE`
once: `moved` and `moved2` (only with `encoder2`) are how far `pos` and
`pos2` read from the start when the motor was cut (a free motor may coast on
a little), `ms` how long it ran. Comparing their signs and ratio shows a
reversed motor, a reversed encoder or a wrong gear ratio.
`ENABLE`, `SET_*` motion and `CONFIGURE_JOINT` on the channel are `NACK
CONFIG` while it runs. `DeviceClient.test_move(ch, travel, duty, timeout_ms)`
sends it and returns the `TEST_MOVE_DONE`.

### FakeDevice

`FakeDevice(phase7=True)` (`--phase7`) lists the three features, every
channel takes an `encoder2` and reports `pos2`. Also, each implying
`--phase7`: `--servo CH`, `--encoder-only CH` (repeatable), `--gear-error
FRACTION`, `--backlash DEG` and `--miswired` (channels 0–3 wired wrong, for
calibration: a reversed open-loop stepper, a 5.2:1 belt configured as 5:1, a
reversed joint encoder, a DC motor whose encoder counts backwards; implies
`--plant`). The device-side `motor.invert`, `encoder.invert` and
`encoder2.invert` settings undo a reversal. The hidden stdin hook `turn <ch>
<rad>` turns a disabled channel's shaft by hand. `native_device` has
`--phase7`, `--servo CH`, `--encoder-only CH` and `turn` too.
