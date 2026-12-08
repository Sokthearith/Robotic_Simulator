# ⚙️ Hardware Abstraction

> Status: 🟡 **built, hardware test pending.** The backend side is ✅:
> transports, the protocol v0 codec, `DeviceClient`, FakeDevice and the device
> manager (§3, Phase 2), `HardwareJoints` (§2), joint ↔ channel mapping (§4)
> and hardware profiles (§5) (Phase 3). The firmware library (§6) is ✅ on the
> PC (`native_device` passes the same conformance suite as FakeDevice) and 🟡
> on the ESP32: it builds for a **placeholder** board, and the bench tests are
> pending. Phase 4 added TCP (backend, FakeDevice, the PC build and an ESP32
> Wi-Fi build) and ports for an STM32 Nucleo-F446RE, a Raspberry Pi Pico and
> an Arduino Mega 2560: they build in CI, nobody has flashed them yet. The
> project owner's own bench is an **ESP32 → CAN → MKS ODrive Mini**
> ([boards/esp32-can-odrive.md](boards/esp32-can-odrive.md)); its driver,
> `ODriveChannel` over TWAI or an MCP2515 (Phase 5, P5-T11), builds and passes
> the conformance suite against a simulated ODrive; the bench tests are
> pending. The step/dir stepper path stays as a generic option.

## 1. The big picture

```mermaid
flowchart TB
    subgraph Backend [Python backend]
        J["Joint API<br/>joint.set_target_position()<br/>joint.get_position()"]
        M["Mapping<br/>gear ratio · direction · zero offset"]
        DC["DeviceClient"]
        J --> M --> DC
    end
    subgraph Firmware [Firmware library · C++]
        P["Protocol handler"]
        CH["Channel = Motor + Encoder + Controller + Limits"]
        SAF["Safety: watchdog · fault latch · E-stop"]
        P --> CH
        SAF -.guards.-> CH
    end
    DC <-->|device protocol| P
    CH --> MOT[[Motor driver]]
    ENC[[Encoder]] --> CH
```

**Key idea:** the backend speaks in **joints** (robot concepts). The device
speaks in **channels** (actuator + feedback). **Mapping** connects the two,
and only the backend knows it.

## 2. Backend joint API

The same API works in simulation and on hardware. Only the source behind it
changes.

(📋 A scripting API like this is planned; it isn't built yet.)

```python
robot = session.robot                  # loaded from robots/mini_scara.yaml
q1 = robot.joint("q1")

q1.set_target_position(math.radians(90))   # SI: radians
q1.set_target_position(90, unit="deg")     # convenience for scripts and notebooks
q1.get_position()        # rad, measured (hardware) or simulated
q1.get_velocity()        # rad/s
q1.state                 # JointState(position, velocity, effort?, t, source, fault?)
```

```python
# backend/src/robotic_simulator/joints/source.py  (✅ Phase 1.5 Step 5)
@dataclass(frozen=True)
class JointState:
    t: float                       # s, on the source's clock
    q: tuple[float, ...]           # position: simulated, or measured on hardware
    qd: tuple[float, ...]          # velocity
    q_cmd: tuple[float, ...]       # last accepted command
    moving: bool                   # (property) any qd != 0

class JointStateSource(ABC):
    kind: Literal["simulated", "hardware"]
    def command(self, q: Sequence[float], qd_max: Sequence[float] | None = None) -> tuple[float, ...]: ...
        # returns the accepted command; qd_max caps each joint's speed (SAFETY.md rule 9)
    def read(self) -> JointState: ...
    def stop(self) -> None: ...    # hold the current position

class SimulatedJoints(JointStateSource):   # ✅ Phase 1.5: clamps to limits; all joints move together at their velocity limits
class HardwareJoints(JointStateSource):    # ✅ Phase 3 (joints/hardware.py): mapping + DeviceClient; rejects (doesn't clamp) out-of-limit commands
```

## 3. Backend hardware modules

All under `backend/src/robotic_simulator/hardware/`.

| Module | Responsibility | Status |
|---|---|---|
| `transports/serial.py` | Serial port on asyncio (pyserial-asyncio-fast) | ✅ 2 |
| `transports/pty.py` | Pseudo-terminal: FakeDevice as a real serial port (Linux, macOS) | ✅ 2 |
| `transports/loopback.py` | In-memory pipe for tests and the in-process FakeDevice | ✅ 2 |
| `transports/tcp.py` | Wi-Fi boards: asyncio TCP client, port 5757, one client per device ([ADR-0010](adr/0010-tcp-transport.md)) | ✅ 4 (P4-T1) |
| `discovery.py` | Port list: name, VID:PID, description, display-only board hint | ✅ 2 |
| `protocol/` | v0 framing, CRC, typed messages, encode and decode | ✅ 2 |
| `devices/client.py` | Handshake, request/ACK/timeout/retry, heartbeat, link health, event callbacks | ✅ 2 |
| `devices/fake.py` | **FakeDevice**: a full protocol implementation in Python with simulated motors and encoders. Used for tests, demos and UI work without hardware. | ✅ 2 |
| `devices/sim_plant.py` | FakeDevice's DC motor under PID (`plant=True`, `--plant`): inertia, damping, friction, saturation, encoder counts, a PID with anti-windup; `pid_tuning` and `SET_GAINS` (ADR-0011) | ✅ 5 (P5-T4) |
| `manager.py` | **DeviceManager**: the connected devices, who controls each, STOP, event fan-out (below) | ✅ 2 |
| `mapping.py` | Joint ↔ channel conversion: positions, velocities, limits (§4) | ✅ 3 (P3-T6) |
| `profiles/` | Hardware profile loader, `hardware-profile/0.1` (§5) | ✅ 3 (P3-T6) |

### Device manager

One `DeviceManager` serves the whole backend. The WebSocket layer calls it
for every `hw.*` message ([WEBSOCKET_API.md §5](WEBSOCKET_API.md#5-hardware--phase-2-motion--phase-3));
each WebSocket is a *session*.

```python
manager.attach(session, listener)         # → devices already connected; events from now on
dev = await manager.connect(session, ConnectSpec("serial", port="/dev/ttyUSB0"))
await manager.stop(session)               # every device; never refused
await manager.clear_fault(session, dev.id, channel=0)
await manager.disconnect(session, dev.id)
await manager.detach(session)             # the WebSocket closed
await manager.shutdown()                  # the backend is exiting
```

| Rule | What the manager does | SAFETY.md |
|---|---|---|
| Motors start disabled | After the handshake: `STOP` with `mode: disable`, whatever the board was doing | rule 1 |
| One controller per device | The connecting session controls it. Others get every event and `HW_BUSY` for `disconnect` and `clear_fault`. When the controller leaves, the next session to ask takes control. | rule 10 |
| STOP always works | `stop` is accepted from every session, for one device or all. It waits for no other manager operation, and the client sends it ahead of everything queued. A missing ACK is `HW_TIMEOUT`. | rule 10 |
| STOP before letting go | `disconnect`, `shutdown` and the last session leaving send `STOP` (`disable`), then close the link. When no session is left, every device is disconnected: nobody could watch it or press STOP. The controlling session leaving while others stay sends `STOP` (`disable`) and frees control. | rule 5 |
| Faults latch | On connect, `GET_STATUS` gives the faults the board already latched (e.g. `WATCHDOG` from a lost link). After that, every `FAULT` is kept per channel until `clear_fault` succeeds, and then `GET_STATUS` is read again: a device-wide fault latches every channel, so clearing one leaves the others. | rule 4 |
| Link lost | An unplugged device is removed, and every session is told (`disconnected`, with the reason) | rules 3, 5 |

**Connecting:** `serial` (any port, pseudo-terminals included) or `fake` (an
in-process FakeDevice, `channels` 1–7) or `tcp` (`host`, `port` 5757 by
default; a device that already has a client answers `# busy`, reported as
`HW_BUSY`). After the handshake, the manager starts telemetry at 50 Hz (capped
by the device) with every field all channels report. Errors carry the
WebSocket error codes: `BAD_MESSAGE`, `HW_NOT_CONNECTED` (missing or busy
port, other protocol version), `HW_BUSY` (port already connected),
`HW_TIMEOUT` (no answer to the handshake).

**Events** (one listener per session; a failing listener is logged and
skipped):

| Event | Fields | WebSocket message |
|---|---|---|
| `DeviceChanged` | `device`, `status` (`connected`/`disconnected`), `transport`, `info` (`HELLO_ACK`), `capabilities`, `controller`, `faults`, `telemetry` (field names), `reason` | `hw.device` |
| `LinkChanged` | `device`, `link` (`ok`/`degraded`/`lost`), `rtt_ms` | `hw.status` (on change and every second) |
| `TelemetryFrame` | `device`, `t` (s, device clock), `channels`: one `{field: value}` per channel, with protocol names (`out` is the controller output) | `hw.telemetry` |
| `FaultRaised` | `device`, `channel` (`None`: whole device), `code`, `message` | `hw.fault` |
| `RecordingStopped` | `recording`, `session` (the one that started it) | `hw.recording`, to that session only |

**Recordings** (Phase 5, [ADR-0012](adr/0012-telemetry-recording-and-analysis.md)):
the manager owns the backend's one `TelemetryRecorder` (`recorder`). It is
configured when a device's telemetry starts or changes rate and gets every
`TELEMETRY` frame before the sessions do (the browser stream is capped at
100 Hz per device; the recorder isn't). One recording at a time, owned by
the session that started it (`start_recording`, `stop_recording`; another
session's start is `HW_BUSY`); a session that closes stops its own, which
stays downloadable.

**For Phase 3 (bench):** many ESP32 boards reset when the serial port opens
(DTR/RTS) and miss a `HELLO` sent while they boot. The firmware library
should answer `HELLO` as soon as it can. If the bench shows handshake
timeouts, add a short wait after opening the port, or a longer handshake
timeout, to `connect` for serial.

## 4. Joint ↔ channel mapping (backend)

A joint and the motor that drives it rarely agree on numbers. The motor may
sit behind a gearbox, be mounted the other way round, or read zero at a
different place. Three numbers fix that:

| Field | Meaning | Default |
|---|---|---|
| `gear_ratio` | Actuator turns per joint turn (metres per metre for a sliding joint). Not 0 | `1` |
| `direction` | `1`, or `-1` when the motor turns the other way | `1` |
| `zero_offset` | Added to the joint value before the gear (rad, or m) | `0` |

```
actuator = (joint + zero_offset) × direction × gear_ratio
joint    = actuator / (direction × gear_ratio) − zero_offset
```

Joint limits are converted to actuator limits and sent in `CONFIGURE_JOINT`,
so the **device enforces them even if the backend crashes**. When
`direction × gear_ratio` is negative, the ends swap: the joint's lower limit
becomes the actuator's maximum. Speed and acceleration limits are sizes, so
they just scale by `|gear_ratio|`.

The code is `hardware/mapping.py`. Everything in it is pure (no hidden
state) and in SI units:

```python
from robotic_simulator.hardware.mapping import ChannelMapping, JointMapping, RobotMapping

m = JointMapping(gear_ratio=4.0, direction=-1, zero_offset=0.25)
m.to_actuator(0.5)                  # -3.0     joint (rad) -> actuator
m.to_joint(-3.0)                    # 0.5      and back
m.velocity_to_actuator(1.0)         # -4.0     no offset for speeds
# Limits: lower, upper, velocity, acceleration. direction × gear_ratio < 0, so min and max swap.
m.limits_to_actuator(-1.0, 1.0, 2.0, 8.0)  # ActuatorLimits(min=-5.0, max=3.0, vel=8.0, acc=32.0)

# A whole robot: joint vectors (in joint order) <-> one value per (device, channel)
r = RobotMapping(("q1", "q2"), (ChannelMapping("q1", "arm", 0, m),))
r.positions_to_actuators([0.5, 0.0])  # {ChannelKey(device='arm', channel=0): -3.0}
r.positions_to_joints({("arm", 0): -3.0}, fallback=[0.0, 0.0])  # (0.5, 0.0)
r.unmapped                                                     # ('q2',)
```

| Name | What it does |
|---|---|
| `JointMapping(gear_ratio, direction, zero_offset)` | One joint ↔ one actuator. Refuses a `gear_ratio` of 0 or not finite, and a `direction` other than ±1 |
| `.to_actuator(q)` / `.to_joint(a)` | Positions |
| `.velocity_to_actuator(qd)` / `.velocity_to_joint(ad)` | Velocities (and accelerations) |
| `.limits_to_actuator(lower, upper, velocity?, acceleration?)` | Joint limits → `ActuatorLimits(min, max, vel, acc)` |
| `ChannelMapping(joint, device, channel, mapping)` | One joint on one channel; `.key` is a `ChannelKey(device, channel)` |
| `RobotMapping(joint_order, channels)` | The whole robot. A joint maps at most once, and a channel drives at most one joint |
| `.positions_to_actuators(q)` / `.velocities_to_actuators(qd)` | Joint vector → `{ChannelKey: value}`, mapped joints only |
| `.positions_to_joints(values, fallback?)` / `.velocities_to_joints(...)` | `{(device, channel): value}` → joint vector; unmapped joints take `fallback` |
| `.limits_to_actuators(lower, upper, velocity?, acceleration?)` | Limit vectors (joint order) → `{ChannelKey: ActuatorLimits}` |
| `.for_joint(name)`, `.for_channel(device, ch)`, `.mapped`, `.unmapped`, `.devices` | Lookups |

The `hw.map` WebSocket message
([WEBSOCKET_API.md §5](WEBSOCKET_API.md#5-hardware--phase-2-motion--phase-3))
uses the same three fields, with the same meaning.

## 5. Hardware profile (separate from the robot file)

The same robot can run on different boards, so the board-specific details
live in their own file. A profile says which **devices** there are (how to
reach each one, and what motor and encoder each channel has), and which
**joint** drives which channel:

```yaml
# hardware/my_scara_esp32.yaml
schema: hardware-profile/0.1
robot: mini_scara
devices:
  - name: arm_controller
    transport: {type: serial, port: auto, match_vid_pid: "10C4:EA60", baud: 921600}
    channels:
      - ch: 0
        motor:   {type: stepper_closed_loop, steps_per_rev: 200, microsteps: 16}
        encoder: {type: as5047_spi, cpr: 16384}       # configured ONCE, here
        pid:     {kp: 8.0, ki: 0.5, kd: 0.05}
mapping:
  q1: {device: arm_controller, channel: 0, gear_ratio: 5.18, direction: 1, zero_offset: "0deg"}
```

| Key | What goes there |
|---|---|
| `schema` | Always `hardware-profile/0.1` |
| `robot` | The name of the robot file it is for |
| `devices[].transport` | `{type: serial, port, match_vid_pid?, baud?}`, or `{type: fake}` for an in-process FakeDevice. `port: auto` finds the board by `match_vid_pid`. `baud` defaults to 921600 |
| `devices[].channels[]` | `ch` (from 0); `motor` and `encoder`: a `type` the device lists in `CAPABILITIES`, plus settings that go to the device as they are; `pid?`: `kp`, `ki`, `kd`, `i_max?` |
| `mapping.<joint>` | `{device, channel, gear_ratio?, direction?, zero_offset?}` (§4), or `null` to leave the joint unmapped |

Units work as in robot files: `zero_offset: "12.5deg"` or `"3mm"`, and a
plain number is SI.

**Start from an example:**

- [`profiles/two_link_arm_fake.yaml`](../profiles/two_link_arm_fake.yaml):
  the two-link arm on a simulated FakeDevice. No hardware needed.
- [`profiles/placeholder_esp32.yaml`](../profiles/placeholder_esp32.yaml):
  one closed-loop stepper on a generic ESP32 board. Every invented value is
  marked `PLACEHOLDER (NEEDS_HUMAN)`.
- [`profiles/esp32_odrive_can.example.yaml`](../profiles/esp32_odrive_can.example.yaml):
  the owner's bench, ESP32 → CAN → one MKS ODrive Mini (motor
  `{type: odrive_can, node_id: 2}`, encoder `{type: odrive}`, gear ratio 100).

**Editor support:** the JSON Schema is
[`docs/schema/hardware-profile-0.1.json`](schema/hardware-profile-0.1.json).
The examples start with
`# yaml-language-server: $schema=../docs/schema/hardware-profile-0.1.json`,
which gives autocompletion and inline checks in VS Code with the YAML
extension. The schema is generated from the loader's models
(`.venv/bin/python -m robotic_simulator.hardware.profiles`), and a test fails
if the committed file is out of date.

**Checks.** The loader (`hardware/profiles/`) reports every problem at once,
each with the file, the line and the field, like the robot loader:

```
profiles/my_arm.yaml:5: device 'arm': transport.prot: unknown field (did you mean 'port'?)
profiles/my_arm.yaml:20: mapping.elbw: 'two_link_arm' has no moving joint 'elbw' (did you mean 'elbow'?) (joints: shoulder, elbow)
profiles/my_arm.yaml:20: mapping.elbow.channel: channel 0 of 'arm' is already mapped to 'shoulder'; a channel can drive only one joint
```

It refuses a profile for another robot, an unknown joint, a channel mapped
twice, a device or channel the profile doesn't define, two devices with one
name, a channel listed twice, a `gear_ratio` of 0, and a `zero_offset` in the
wrong kind of unit (an angle for a sliding joint, say).

**Robot defaults.** The `hardware:` block in the robot file
([ROBOT_DESCRIPTION.md §7](ROBOT_DESCRIPTION.md#7-hardware-mapping--parsed-and-validated-now-used-for-motion-in-phase-3))
holds a *default* mapping. A hardware profile overrides it, joint by joint:

```python
from robotic_simulator.hardware.profiles import load_profile, merge_mapping
from robotic_simulator.model import load_robot

robot = load_robot("robots/two_link_arm.yaml")
profile = load_profile("profiles/two_link_arm_fake.yaml", robot)  # also checked against the robot
mapping = merge_mapping(robot, profile)                            # a RobotMapping (§4)
```

A joint the profile maps uses the profile's entry. A joint the profile maps
to `null` is unmapped. Any other joint keeps its robot-file default, which
must then name a device and a channel the profile defines.

| Name | What it does |
|---|---|
| `load_profile(path, model?)` / `load_profile_text(text, filename, model?)` | → `HardwareProfile`; raises `HardwareProfileError` (`.problems`, each with `file`, `line`, `message`) |
| `HardwareProfile` | `name`, `robot`, `devices` (`DeviceConfig`: `name`, `transport`, `channels`), `mapping` (`ChannelMapping`s), `unmapped`, `source`; `.device(name)` |
| `ChannelConfig` | `ch`, `motor`, `encoder` (the `CONFIGURE_JOINT` dicts), `pid` |
| `check_against_model(profile, model)` | The robot checks alone, as a list of problems |
| `merge_mapping(model, profile?)` | Robot defaults + profile → `RobotMapping` |

## 6. Firmware library (🟡 Phases 3–4)

> Status: ✅ on the PC, 🟡 on the ESP32. The library is in
> [`firmware/lib/RoboSimDevice/`](../firmware/README.md). Its PC build,
> `native_device`, passes the shared device conformance suite
> (`backend/tests/device_conformance.py`) like FakeDevice does. The ESP32 port
> builds for a placeholder board; nobody has flashed it yet
> ([HARDWARE_TESTS.md](HARDWARE_TESTS.md)). Phase 4: the library also builds
> for 8-bit AVR, with its memory sizes as settings in `config.h` (below), and
> the STM32, RP2040 and Arduino Mega ports build in CI with 0 library warnings
> (🟡 not flashed; [PLAN-phase-4.md](PLAN-phase-4.md)). It also has TCP
> transports (`transport/`): `TcpServerTransport` for any Arduino Wi-Fi board
> and `PosixTcpTransport` for the PC.

The library is generic: it knows about **channels**, never about a robot.
A board port plugs in the parts that are specific to the board (the motor
drivers, the encoders, the serial link, the clock) and the library does the
rest: the protocol, limits, the PID loop, the watchdog, faults and telemetry.

This is the ESP32 placeholder application, shortened
([`firmware/src/esp32_placeholder/main.cpp`](../firmware/src/esp32_placeholder/main.cpp)):

```cpp
#include <Arduino.h>
#include <RoboSimDevice.h>
#include "board_config.h"              // every pin and part, nothing else
using namespace robosim;
using namespace robosim::esp32;

// The board port: concrete drivers (static storage: the device is ~38 KB)
StepDirMotor              motor0(board::motor0());     // IMotor: step/dir/enable
QuadratureEncoder         encoder0(board::encoder0()); // IEncoder: A/B on the PCNT counter
PidChannel                ch0(motor0, encoder0);       // a Channel with its own PidController
ClosedLoopStepperSettings settings0(motor0, encoder0); // IDriverSettings: CONFIGURE_JOINT's motor/encoder
Esp32Board                esp32board(board::boardConfig()); // IBoard
StreamTransport           transport(Serial);           // ITransport over Serial

RoboSimDevice device("robosim-esp32", "placeholder-esp32", "0.1.0");  // name, board, fw

void controlTick(void*, float dt) { device.controlTick(dt); }

void setup() {
  motor0.begin();                                  // driver off first (SAFETY.md rule 1)
  esp32board.begin();                              // lock, E-stop input, uid
  Serial.begin(board::kBaud);
  device.addChannel(ch0, settings0.channelInfo()); // channel 0, + what CAPABILITIES says
  device.begin(transport, esp32board);             // motors stay off; HELLO is answered from here
  esp32board.startControlTask(&controlTick, nullptr);  // a 1 kHz FreeRTOS task
}

void loop() {
  device.poll();                // protocol, STOP first, watchdog, faults, telemetry
}
```

`controlTick(dt)` runs every channel's control loop once: read the encoder,
check the limits and the following error, step the trajectory, run the PID,
command the motor. Call it at a fixed rate (1 kHz) from a timer task.
`poll()` does everything else; call it as often as possible.

### Interfaces

| Interface | Methods | Implementations |
|---|---|---|
| `ITransport` | `available()`, `read()` (one byte, or -1, never blocks), `write(data, length)` | 🟡 `StreamTransport` (any Arduino `Stream`: Serial; in the ESP32 port, also used by STM32), 🟡 `TcpServerTransport` (any Arduino `WiFiServer`, one client, `# busy` to a second), ✅ `PtyTransport` and `PosixTcpTransport` (`native_device`), ✅ `MemoryTransport` (tests) |
| `IBoard` | `micros()` (64-bit, never wraps), `estopActive()`, `uid()`, `vbus(&volts)`, `lock()` / `unlock()` | 🟡 `Esp32Board` (FreeRTOS mutex, 1 kHz control task), 🟡 `Stm32Board` (1 kHz timer interrupt; the lock masks it in the NVIC), 🟡 `Rp2040Board` (control loop on core 1, pico-sdk mutex), 🟡 `ArduinoBoard` (Timer1 interrupt; the lock masks it), ✅ `PosixBoard` (`native_device`) |
| `IMotor` | `enable()`, `disable()`, `enabled()`, `setOutput(u)`, `capabilities()` → `MotorCapabilities {max_output, velocity_output, current_sense}`, `current()` | 🟡 `StepDirMotor` (ESP32: a hardware timer; STM32: 32-bit timer PWM), 🟡 `PioStepMotor` (RP2040 PIO), 🟡 `PwmHBridgeMotor` (DC, Arduino), ✅ `SimMotor`; 📋 `HobbyServo`, ODrive over CAN (Phase 5), 🔮 `BldcFocMotor` |
| `IEncoder` | `begin()`, `update(dt)` (once per tick, before reading), `readCounts()`, `position()`, `velocity()`, `healthy()` | 🟡 `QuadratureEncoder` (ESP32 PCNT, overflow handled), 🟡 `TimerEncoder` (STM32 timer encoder mode, 16 bits extended in software), 🟡 `PioQuadratureEncoder` (RP2040 PIO), 🟡 `InterruptQuadratureEncoder` (Arduino pin interrupts), ✅ `SimEncoder`; 📋 `As5047Encoder` (SPI), `As5600Encoder` (I²C), `AbzEncoder` (+ index homing), `StepCountEncoder` (open-loop fallback) |
| `IController` | `update(target, measured, dt)` → `u`, `reset()`, `setGains(PidGains)` (also while running, for `SET_GAINS`: the integral is kept, clamped to the new `i_max`), `setOutputLimit(limit)`, `shift(delta)` (after `SET_ZERO`) | ✅ `PidController` (anti-windup, derivative on measurement); 📋 `PassThrough` |
| `IChannel` | What `RoboSimDevice` drives: `begin()`, `configure(limits, pid*, stop_mode)`, `enable()`, `setPosition(pos, vel_max)`, `setVelocity(vel)`, `stop(mode)`, `update(dt)`, `setZero(pos)`, `raiseFault(code)`, `clearFault()`, `takeNewFault(&code)`, `state()` → `{enabled, homed, fault}`, `telemetry(signal)`, `setGains(gains, count)` (by name, `SET_GAINS`), `checkEnable()` (default Ok: called for every channel of an `ENABLE` before any is enabled; anything else refuses it, nothing enabled), `refusal()` (default none: the `msg` for a refused `ENABLE` or `SET_GAINS`) | ✅ `Channel` (the loop on this board); 🟡 `ODriveChannel` (the loop in an ODrive, over CAN, P5-T11: tested against `SimODrive`, bench tests pending) |
| `ChannelInfo` (a struct) | What a channel reports in `CAPABILITIES`: `motor`, `encoder` and `control` types, `telemetry` fields, `max_rate_hz`, an optional `settings`, and optional `gains` (the names `SET_GAINS` takes; with them the device lists `pid_tuning`) | ✅ `ChannelInfo::defaults()` (FakeDevice's channel), ✅ `ChannelInfo::pidDefaults()` (the same with `kp`, `ki`, `kd`, `i_max`), 🟡 `ClosedLoopStepperSettings::channelInfo()` |
| `IDriverSettings` | `configure(motor, encoder)`: applies `CONFIGURE_JOINT`'s `motor` and `encoder` objects (steps per rev, microsteps, CPR…) to the drivers; `false` refuses with `NACK CONFIG`, whose `msg` is `refusal()` when the settings give one | 🟡 `ClosedLoopStepperSettings` (ESP32, STM32, RP2040: one copy each for now), 🟡 `DcQuadratureSettings` (Arduino), 🟡 `ODriveChannel`'s node check (`motor.node_id` must be the firmware's) |
| `ICanBus` | `begin()`, `send(frame)`, `receive(&frame)` (neither blocks), `healthy()`, `stats()`, `dropPending(mask, match)` (drop queued standard-id frames not yet sent, the controller's own too if a register write can abort it; never blocks; default none), `sendFirst(frame)` (ahead of the queue; default `send`); classic CAN frames | 🟡 `TwaiCanBus` (ESP32's own controller + a transceiver), 🟡 `Mcp2515CanBus` (an MCP2515 SPI module, autowp-mcp2515), ✅ `SimCanBus` (tests, `native_device --odrive`) |

`Channel` (or `PidChannel`, which brings its own `PidController`) ties one
motor, one encoder and one controller together with the limits, a
trapezoidal trajectory and the latched faults. Every board whose loop runs on
the board uses that same one. The device holds it as an `IChannel`, so a
channel whose loop runs in a drive (an ODrive over CAN) can stand in its
place without changing `Channel`.

**A channel that delegates its loop: `ODriveChannel`** (P5-T11,
[ADR-0014](adr/0014-odrive-can-channel.md)). The ODrive runs the current,
velocity and position loops at 8 kHz; the channel keeps everything else that
makes a channel a channel, on the ESP32: the limits (checked before anything
is sent), the trapezoidal trajectory, the following-error and `LIMIT` checks,
the latched faults, STOP and the watchdog. Each tick it reads the CAN bus,
checks the drive (heartbeat, axis error, closed loop reached, a restart),
and streams the trajectory to it: the ODrive stays in position mode
(`POSITION_CONTROL`, `PASSTHROUGH`) from `ENABLE` on and gets one
`Set_Input_Pos` with the trajectory's speed as `vel_ff` every 5 ms while
moving, every 10 ms at rest. A stream that stops leaves the drive holding a
position, never running at an old speed. `ENABLE` sends velocity 0, the
position to hold, the mode, the drive's own limits (`Set_Limits`) and then
closed loop, each queued only after the one before it, and only for a drive
that sent a heartbeat in the last 500 ms with no axis error (else `NACK
DRIVER`); the back ends keep frame order (an ordered software queue feeding
the controller one frame at a time: the MCP2515's three buffers go out
highest first). Disabling drops the axis's frames still queued
(`dropPending`) before IDLE, so nothing held for an unpowered drive reaches
it later. It asks for the encoder estimate every
10 ms (unless the ODrive sends it unasked) and the current every 100 ms
(RTR frames). STOP `disable` and every fault except `LIMIT` put the axis in
IDLE in the same tick; the watchdog does the configured `stop_mode`, like
every channel. A drive that restarted latches `DRIVER` and clears `homed`
and the `SET_ZERO` offset (its encoder count started over). Its gains are
the ODrive's own (`pos_gain`, `vel_gain`, `vel_integrator_gain`):
`SET_GAINS` sends `Set_Pos_Gain` and `Set_Vel_Gains` over CAN, never a value
the drive wasn't given. Channels on one bus share an `ODriveBus`, which
hands each received frame to the channel of its node id; a board just writes
`ODriveChannel ch(can, node_id)`. About 340 B per channel, no heap.

**Encoder settings are given once,** in `CONFIGURE_JOINT` or compiled in.
After that every read is just `position()`; callers never pass the encoder
type.

**Threading.** One lock, the board's, keeps the two loops apart.
`controlTick()` holds it for the whole tick. `poll()` takes it only around
each access to the channels, and never while it writes to the serial link, so
a slow write never delays the control loop. A board that runs both on one
thread (the PC build) leaves `lock()` and `unlock()` empty; the ESP32 uses a
FreeRTOS mutex with priority inheritance, and the RP2040 a pico-sdk mutex
(the control loop runs on core 1). On a single-core board without an RTOS
(the STM32 and Arduino ports), `controlTick()` runs in a timer interrupt:
`lock()` from `loop()` masks that one interrupt (a tick that falls due waits,
late but not lost), and does nothing inside the tick. Apart from that case,
never call `lock()` or `unlock()` from an interrupt.

**Memory.** No heap at all: everything lives in the `RoboSimDevice` object,
about **38 KB** of static storage with the defaults. Most of it is the receive
queue, **64 messages × 520 B** (about 33 KB); the rest is the decoder
(~1.7 KB), the encoder (~0.5 KB) and the telemetry buffer (~0.9 KB). A device
has **at most 7 channels**, because `STATUS` and `TELEMETRY` must each fit
one 512-byte line (`addChannel()` refuses an eighth).

**Memory settings.** The sizes are compile-time settings in
[`firmware/lib/RoboSimDevice/src/config.h`](../firmware/lib/RoboSimDevice/src/config.h).
A board's PlatformIO env overrides them with `-D` flags, and each is checked
by a `static_assert`, so a value out of range stops the build with the reason:

| Setting | Meaning | Default (ESP32, STM32, RP2040, PC) | Arduino Mega 2560 |
|---|---|---|---|
| `ROBOSIM_RX_QUEUE_DEPTH` | Messages waiting between two `poll()` calls (STOP never waits); 1–255 | 64 | 4 |
| `ROBOSIM_MAX_CHANNELS` | Channel table size; 1–7 | 7 | 2 |
| `ROBOSIM_MAX_TELEMETRY_FIELDS` | `SET_TELEMETRY` fields kept (more → `NACK CONFIG`); the telemetry buffer holds channels × fields values; 5–96 | 16 | 5 (each field once; with 8, RAM goes just over 75 %) |
| `ROBOSIM_TEXTS_IN_FLASH` | `NACK` / `FAULT` texts kept in flash, not RAM (AVR only) | off | on |
| **Device object** | | **~38 KB** | **~4.2 KB** (the whole `arduino_mega2560` app: 74.8 % of 8 KB RAM) |

A smaller queue still keeps STOP ahead of the messages queued with it; only a
burst of more than `ROBOSIM_RX_QUEUE_DEPTH` messages in one `poll()` gets its
oldest handled before a STOP that comes after them. The settings change sizes,
never the protocol: the same lines are accepted, refused and answered.

**Limits are checked as the host sent them.** The control loop works in
32-bit floats, but a `SET_POSITION` target or `SET_VELOCITY` speed is
compared with the limits in double first, so the device refuses exactly what
FakeDevice refuses (DEVICE_PROTOCOL.md §6).

**On AVR, `double` is 32 bits.** avr-gcc makes `double` the same size as
`float`, so on an Arduino Mega the "double first" compare above is a float
compare: a value within a float's rounding of a limit isn't told apart from
it. Nothing tries to emulate a 64-bit double there. The numbers the device
sends are written with 7 significant digits (`3.141593`, `0.1`), because
avr-libc's `printf` has no floating point and its `strtod` isn't correctly
rounded; the 32-bit boards write Python's shortest `repr()` form. avr-gcc also
has no C++ standard library, so the library uses only the C headers and a few
helpers in `compat.h` (`robosim::isfinite`, `fabs`, `sqrt`, `lround`…).

### Board support

| Board | Phase | Status | Notes |
|---|---|---|---|
| PC (`native_device`) | 3 | ✅ | Simulated channels on a pseudo-terminal; passes the device conformance suite. `--odrive N`: the first N channels are ODrive channels on a simulated CAN bus (P5-T11) |
| ESP32 (placeholder board, step/dir stepper) | 3 | 🟡 builds in CI, bench tests pending (RAM 20.0 %, flash 26.4 %) | Reference port: PCNT for quadrature, a hardware timer for steps, a FreeRTOS control task. Pins and parts are `PLACEHOLDER (NEEDS_HUMAN)` |
| ESP32 over Wi-Fi (`esp32_placeholder_wifi`) | 4 | 🟡 builds in CI, HT-7 pending (RAM 22.8 %, flash 35.6 %) | The same app serving protocol v0 on TCP 5757; credentials from a git-ignored `wifi_secrets.h` |
| ESP32 → CAN → MKS ODrive Mini (the owner's bench, `esp32_odrive`) | 5 | 🟡 builds in CI, passes the conformance suite against a simulated ODrive (`native_device --odrive 2`), HT-10…HT-15 pending (TWAI: RAM 19.9 %, flash 26.5 %; MCP2515: RAM 20.0 %, flash 26.4 %) | The ODrive runs its own loop; TWAI or MCP2515 ([ADR-0014](adr/0014-odrive-can-channel.md), [boards/esp32-can-odrive.md](boards/esp32-can-odrive.md)) |
| STM32 (Nucleo-F446RE) | 4 | 🟡 builds in CI, bench tests pending (RAM 36.5 %, flash 12.7 %) | Example wiring ([page](boards/stm32-nucleo-f446re.md)): TIM2 PWM step pulses, TIM3 encoder mode, `controlTick` in a 1 kHz TIM7 interrupt; Arduino core stm32duino |
| RP2040 (Raspberry Pi Pico) | 4 | 🟡 builds in CI, bench tests pending (RAM 17.7 %, flash 3.8 %) | Example wiring ([page](boards/rp2040-pico.md)): PIO for step pulses and encoders, control loop on core 1; arduino-pico, platform pinned to a commit |
| Arduino Mega 2560 (AVR) | 4 | 🟡 builds in CI, bench tests pending (RAM 74.8 %, flash 19.8 %) | Example with reduced settings ([page](boards/arduino-mega2560.md)): queue 4, 2 channels, 5 telemetry fields, a DC motor on an H-bridge. **Uno: not with protocol v0**, which needs a 512-byte line plus the decoder in 2 KB of RAM; it needs the binary protocol v1 |

Firmware build system: **PlatformIO** (one project, one environment per
board, each building only its own `src/<env>/`). How to build and run each
environment is in [DEVELOPMENT.md](DEVELOPMENT.md#firmware).

## 7. Adding new hardware: checklist

- [ ] Implement `IMotor` / `IEncoder` for the new part (firmware only)
- [ ] Report it in `CAPABILITIES`
- [ ] Add a hardware profile example
- [ ] Run the conformance tool against it: `robotic-simulator conformance --serial PORT` ([CONFORMANCE.md](CONFORMANCE.md)), level `protocol` first
- [ ] Nothing in the backend or frontend should need to change. If it does, the abstraction leaked: open an issue.
