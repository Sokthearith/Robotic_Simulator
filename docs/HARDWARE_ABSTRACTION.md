# ⚙️ Hardware Abstraction

> Status: 🟡 **partly built.** The backend side of Phase 2 is ✅: transports,
> the protocol v0 codec, `DeviceClient`, FakeDevice and the device manager
> (§3). Mapping, `HardwareJoints`, hardware profiles and the firmware library
> are 📋 Phases 3–4. The first target is an **ESP32 on the project owner's
> custom closed-loop stepper PCB**, with one motor and one encoder (Phase 3).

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
class HardwareJoints(JointStateSource):    # 📋 Phase 3: mapping + DeviceClient; rejects (doesn't clamp) out-of-limit commands
```

## 3. Backend hardware modules

All under `backend/src/robotic_simulator/hardware/`.

| Module | Responsibility | Status |
|---|---|---|
| `transports/serial.py` | Serial port on asyncio (pyserial-asyncio-fast) | ✅ 2 |
| `transports/pty.py` | Pseudo-terminal: FakeDevice as a real serial port (Linux, macOS) | ✅ 2 |
| `transports/loopback.py` | In-memory pipe for tests and the in-process FakeDevice | ✅ 2 |
| `transports/tcp.py` | Wi-Fi boards | 📋 4 |
| `discovery.py` | Port list: name, VID:PID, description, display-only board hint | ✅ 2 |
| `protocol/` | v0 framing, CRC, typed messages, encode and decode | ✅ 2 |
| `devices/client.py` | Handshake, request/ACK/timeout/retry, heartbeat, link health, event callbacks | ✅ 2 |
| `devices/fake.py` | **FakeDevice**: a full protocol implementation in Python with simulated motors and encoders. Used for tests, demos and UI work without hardware. | ✅ 2 |
| `manager.py` | **DeviceManager**: the connected devices, who controls each, STOP, event fan-out (below) | ✅ 2 |
| `mapping.py` | Joint ↔ channel conversion | 📋 3 |
| `profiles/` | Hardware profile files (§5) | 📋 3 |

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
in-process FakeDevice, `channels` 1–7). `tcp` answers `NOT_AVAILABLE` until
Phase 4. After the handshake, the manager starts telemetry at 50 Hz (capped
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

**For Phase 3 (bench):** many ESP32 boards reset when the serial port opens
(DTR/RTS) and miss a `HELLO` sent while they boot. The firmware library
should answer `HELLO` as soon as it can. If the bench shows handshake
timeouts, add a short wait after opening the port, or a longer handshake
timeout, to `connect` for serial.

## 4. Joint ↔ channel mapping (backend)

```
actuator = (joint + zero_offset) × direction × gear_ratio
joint    = actuator / (direction × gear_ratio) − zero_offset
```

Joint limits are converted to actuator limits and sent in `CONFIGURE_JOINT`,
so the **device enforces them even if the backend crashes**.

## 5. Hardware profile (separate from the robot file)

The same robot can run on different boards, so the board-specific details
live in their own file:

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

The `hardware:` block in the robot file ([ROBOT_DESCRIPTION.md §7](ROBOT_DESCRIPTION.md#7-hardware-mapping--parsed-and-validated-now-used-for-motion-in-phase-3))
holds a *default* mapping. A hardware profile overrides it.

## 6. Firmware library (📋 Phase 3)

```cpp
// The board port wires concrete drivers into generic channels
#include <RoboSimDevice.h>

QuadratureEncoder enc0(PIN_A, PIN_B, /*cpr=*/4000);     // or As5047Encoder enc0(SPI, CS_PIN);
StepDirMotor      mot0(PIN_STEP, PIN_DIR, PIN_EN);
Channel           ch0(mot0, enc0);                       // PID + limits + fault checks

RoboSimDevice device("esp32-stepper", "custom-pcb-r1", FW_VERSION);

void setup() {
  device.addChannel(ch0);
  device.begin(Serial, 921600);      // transport: any Stream (Serial, WiFiClient…)
}
void loop() {
  device.poll();                      // protocol, watchdog, telemetry
}
// The control loop runs in a hardware timer ISR / RTOS task at 1–10 kHz
```

### Interfaces

| Interface | Methods | Implementations (planned) |
|---|---|---|
| `IMotor` | `enable()`, `disable()`, `setOutput(u)`, `capabilities()` | `StepDirMotor` (open/closed loop), `PwmHBridgeMotor` (DC), `BldcFocMotor` (🔮), `HobbyServo` |
| `IEncoder` | `begin()`, `readCounts()`, `position()`, `velocity()`, `healthy()` | `QuadratureEncoder` (AB, ESP32 PCNT / STM32 timer), `AbzEncoder` (+ index homing), `As5047Encoder` (SPI), `As5600Encoder` (I²C), `StepCountEncoder` (open-loop fallback) |
| `IController` | `update(target, measured, dt) → u` | `PidController` (anti-windup, derivative on measurement), `PassThrough` |
| `ITransport` | `available()`, `read()`, `write()` | Arduino `Stream` adapter (Serial, WiFiClient) |
| `IBoard` | timers, pins, unique id, E-stop input | `Esp32Board`, `Stm32Board`, `Rp2040Board`, `AvrBoard` (reduced) |

**Encoder settings are given once,** in `CONFIGURE_JOINT` or compiled in.
After that every read is just `position()`; callers never pass the encoder
type.

### Board support plan

| Board | Phase | Notes |
|---|---|---|
| ESP32 (custom stepper PCB) | 3 | Reference implementation, PCNT for quadrature, FreeRTOS control task |
| STM32 (e.g. Nucleo-F446) | 4 | Reference port, hardware encoder timers |
| RP2040 | 4 | PIO for step generation and encoders |
| Arduino Uno / AVR | 4 | Example with reduced features; may need the binary protocol |

Firmware build system: **PlatformIO** (one project, one environment per board).

## 7. Adding new hardware: checklist

- [ ] Implement `IMotor` / `IEncoder` for the new part (firmware only)
- [ ] Report it in `CAPABILITIES`
- [ ] Add a hardware profile example
- [ ] Run the protocol conformance tests against the device (`tools/conformance.py`, 📋)
- [ ] Nothing in the backend or frontend should need to change. If it does, the abstraction leaked: open an issue.
