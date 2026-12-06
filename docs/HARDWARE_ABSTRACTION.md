# ⚙️ Hardware Abstraction

> Status: 📋 **design for Phases 2–4**. Nothing here is implemented yet. The
> first target is an **ESP32 on the project owner's custom closed-loop stepper
> PCB**, with one motor and one encoder (Phase 3).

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

| Module | Responsibility | Phase |
|---|---|---|
| `transports/serial.py` | pyserial port, discovery via `serial.tools.list_ports` (name, VID:PID, description) | 2 |
| `transports/tcp.py` | Wi-Fi boards | 4 |
| `transports/loopback.py` | In-memory pipe for tests | 2 |
| `protocol/json0.py` | v0 framing, CRC, encode and decode | 2 |
| `devices/client.py` | Handshake, request/ACK/timeout/retry, heartbeat, telemetry callbacks | 2 |
| `devices/fake.py` | **FakeDevice**: a full protocol implementation in Python with simulated motors and encoders. Used for tests, demos and UI work without hardware. | 2 |
| `mapping.py` | Joint ↔ channel conversion | 3 |
| `profiles/` | Hardware profile files (§5) | 3 |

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

The `hardware:` block in the robot file ([ROBOT_DESCRIPTION.md §7](ROBOT_DESCRIPTION.md#7-hardware-mapping--phase-3-schema-reserved-now))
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
