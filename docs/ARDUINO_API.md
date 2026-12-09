# 🔌 The simple Arduino API (`RoboSim.h`)

Connect your motors to the Robotic Simulator app with a few lines of Arduino
code. You say **which driver and which pins** each joint has; the app does the
rest over USB or Wi-Fi.

```cpp
#include <RoboSim.h>

void setup() {
  robot.addJoint("base", StepDir(26, 27, 25));   // STEP, DIR, EN pins
  robot.begin();                                 // USB serial
}

void loop() { robot.update(); }
```

> **Status (Phase 5, [ADR-0015](adr/0015-simple-arduino-api.md)).**
> ✅ On the PC: the API and the example sketches pass their tests
> (`firmware/test/test_easy/`, simulated motors and a simulated ODrive), and
> `01_ODriveCAN` passes the device conformance suite at both levels.
> 🟡 On an ESP32: `StepDir`, `PwmHBridge`, `Quadrature`, `ODrive` over TWAI or
> MCP2515, and Wi-Fi build in CI; nobody has flashed them yet. Boards:
> **ESP32** for now; other
> boards use the full [`RoboSimDevice`](HARDWARE_ABSTRACTION.md) API (§6).
>
> **Phase 7 additions** ([ADR-0025](adr/0025-dual-encoders-per-joint.md),
> [ADR-0026](adr/0026-rc-servo-and-encoder-only-channels.md)): `Servo(...)`,
> `PwmHBridge::inIn(...)`, `.frequency(hz)`, `As5047(cs)`, `As5600()`,
> `.jointEncoder(...)`, `.pidFollows(...)` and `robot.addEncoder(...)`.
> ✅ Built for the ESP32 and tested on the PC (simulated servo, simulated
> magnetic encoders that are read through their raw one-turn angle, the
> joint encoder's `pos2`, `NO_MOTOR` on an encoder-only joint).
> 🟡 Not on a bench yet: dual-PWM bridges (HT-30), AS5047/AS5600 (HT-31),
> the RC servo's "no pulses while disabled" (HT-34), an encoder-only joint
> (HT-35) in [the Phase 7 plan](PLAN-phase-7.md).

**Don't want to write it by hand?** The robot editor's Hardware tab can
generate this sketch from a hardware profile: see
[HARDWARE_SETUP.md](HARDWARE_SETUP.md).

---

## Quick start (10 minutes)

### 1. Install the library

**Arduino IDE.** Copy the folder `firmware/lib/RoboSimDevice` of this
repository into your Arduino libraries folder (`Documents/Arduino/libraries`
on Windows and macOS, `~/Arduino/libraries` on Linux), then restart the IDE.
For a CAN module (MCP2515), also install **autowp-mcp2515** from the Library
Manager (search "mcp2515"). In **Tools → Board**, pick your ESP32 board.

**PlatformIO.** The project in `firmware/` already has it. In your own
project, point `lib_deps` at the folder:
`lib_deps = symlink:///path/to/Robotic_Simulator/firmware/lib/RoboSimDevice`.

### 2. Open an example and upload it

**File → Examples → RoboSimDevice**:

| Example | What it shows |
|---|---|
| `01_ODriveCAN` | One MKS ODrive Mini on CAN (an MCP2515 module, or the ESP32's own CAN) |
| `02_StepDir` | Two steppers: one open loop, one with an encoder |
| `03_WiFi` | The same robot, connected over Wi-Fi instead of USB |
| `04_RCServo` | An RC servo (SG90, MG996R…) as a joint, on its own supply |

Change the pins to yours, then upload.

### 3. Connect the app

Start the app, switch to **Hardware**, pick the board's serial port (or, for
Wi-Fi, its address) and connect. Your joints are channels 0, 1, 2… in the
order of your `addJoint()` lines. The hardware profile maps each channel to a
joint of your robot, with its gear ratio and limits (see
[below](#where-the-gear-ratio-and-the-limits-go)).

---

## How a sketch works

1. **`setup()`**: one `robot.addJoint(...)` per joint, then `robot.begin()`
   (or `robot.beginWiFi(...)`). Each driver is set up right away with its
   motor **off**. Nothing moves until the app sends Enable.
2. **The first `robot.update()`** starts the robot: the protocol and a 1 kHz
   control loop (its own task on the ESP32).
3. **`loop()`**: call `robot.update()` as often as possible. Avoid `delay()`:
   the board must answer the app within milliseconds.

**If something is wrong, the robot does not start.** A pin that can't be
used, two joints with the same name, too many joints: the board prints the
reason on the serial port every 2 seconds, for example

```text
# robosim: not started: joint "arm": StepDir: STEP and DIR pins are needed
```

It never starts with a joint missing: the channels after it would shift, and
the app would move the wrong motor. `robot.ok()` and `robot.error()` tell
your own code the same thing.

---

## The drivers

Each joint has a **motor driver**, and some have an **encoder**. They are
plain values: write them inside `addJoint(...)`. Options chain on with dots.

### `StepDir(step, dir, enable = -1)`: a stepper driver

A4988, DRV8825, TMC2209 in step/dir mode, and the like.

```cpp
robot.addJoint("base", StepDir(26, 27, 25));                              // open loop
robot.addJoint("shoulder", StepDir(16, 17, 4), Quadrature(32, 33, 4000)); // with an encoder
```

- **Without an encoder** it runs open loop: the position is the steps it
  sent. A stalled motor isn't noticed; add an encoder where that matters.
- **With an encoder** it runs closed loop on the measured position, and a
  stall shows up as a following error (the motor is switched off).

| Option | Default | Meaning |
|---|---|---|
| `.stepsPerRev(n)` | 200 | Full steps per turn (1.8° motor: 200) |
| `.microsteps(n)` | 16 | As set on the driver: 1, 2, 4 … 256 |
| `.maxStepRate(n)` | 20000 | The fastest step rate (steps/s) |
| `.reversed()` | | The motor turns the other way |
| `.enableActiveHigh()` | EN low = on | For a driver whose EN pin is high to switch on |

The hardware profile's `steps_per_rev` and `microsteps` replace the first two
when the app connects.

### `PwmHBridge(pwm, dir)`: a DC motor driver

Always with an encoder: `robot.addJoint("arm", PwmHBridge(18, 19), Quadrature(32, 33, 1320));`

| Option | Meaning |
|---|---|
| `.in2(pin)` | A bridge with IN1 + IN2 inputs and a separate PWM (L298N, TB6612FNG): `dir` is then IN1 |
| `.enablePin(pin, activeHigh = true)` | An enable or standby pin (TB6612FNG STBY) |
| `.reversed()` | The motor turns the other way |
| `.deadband(effort)` | Efforts up to this (0 … 0.5) switch the motor off: no humming |
| `.frequency(hz)` | The PWM frequency, 100 … 40000 Hz (ESP32). Default 1 kHz; `20000` is above hearing |

**`PwmHBridge::inIn(in1, in2)`: a dual-PWM bridge.** For drivers whose two
inputs both take PWM and that have no separate speed pin: DRV8871, BTS7960
(RPWM / LPWM), an L298N with its ENA jumper on, a TB6612FNG with PWMA tied
high. Forward puts the duty on IN1 (IN2 low), reverse on IN2 (IN1 low), off
is both low (coast). Both inputs are never high together, and a change of
direction sets both to 0 first.

```cpp
robot.addJoint("arm", PwmHBridge::inIn(18, 19).frequency(20000), Quadrature(32, 33, 1320));
```

### `Servo(pin, min_us, max_us, range_deg)`: an RC servo

A hobby servo (SG90, MG996R, a 270° servo…) on one signal pin. It closes its
own position loop: the board sends a 50 Hz pulse whose width is the angle,
`min_us` at one end of `range_deg` degrees of travel and `max_us` at the other.
Angle 0 is the middle pulse. Check the servo's data sheet: 500 … 2500 µs over
180° is common, 1000 … 2000 µs over 90° is the safe default.

```cpp
robot.addJoint("gripper", Servo(13, 500, 2500, 180));           // starts at the middle
robot.addJoint("wrist", Servo(14, 500, 2500, 180).park(-30));   // starts at -30°
```

- Its position is the **angle the board commanded**: the board can't measure
  a hobby servo. For a real reading, add a joint encoder (`.jointEncoder()`).
- **No pulses while disabled**: most servos then go limp. At Enable it
  **jumps** to its park angle (`.park(deg)`, 0 by default) as fast as it can:
  keep hands and parts clear.
- Moves are still limited in speed and acceleration by the board, so the
  servo only sees a smooth path.
- **Power it from its own 5–6 V supply**, never from the board's 5V or 3V3
  pin, and join the grounds. A stalling servo draws amps.

The hardware profile may send `min_us`, `max_us`, `range` (rad) and `park`
(rad) to replace the sketch's values; a park outside ±range/2 is refused.

### `As5047(cs)` and `As5600()`: magnetic encoders

Absolute within one turn, so the position is right from power-on (within a
turn); the board counts the turns.

| | `As5047(cs)` | `As5600()` |
|---|---|---|
| Bus | SPI: SCK 18, MISO 19, MOSI 23 (ESP32 VSPI) + its own CS pin | I2C: SDA 21, SCL 22 |
| Resolution | 14 bits (16384 per turn) | 12 bits (4096 per turn) |
| Several on a board | yes, one CS pin each (the bus is shared, also with an MCP2515) | **one per bus**: its address is fixed |
| Faults | a parity error or the error flag | no magnet |

Three bad readings in a row latch an `ENCODER` fault (the motor is switched
off). `.reversed()` counts the other way. Either one goes where a
`Quadrature(...)` goes:

```cpp
robot.addJoint("base", StepDir(26, 27, 25), As5047(5));
robot.addJoint("arm", PwmHBridge(18, 19), As5600());
```

Power them from 3.3 V (the AS5047's jumper set for 3.3 V).

### `.jointEncoder(encoder)` and `.pidFollows(...)`: a second encoder

A second encoder **on the joint**, after the gearbox, beside the motor's.
The app reads it as `pos2` and can then check the gear ratio, backlash and
direction against the motor's encoder (the calibration wizard,
[ADR-0025](adr/0025-dual-encoders-per-joint.md)). Chain it on `addJoint(...)`:

```cpp
robot.addJoint("elbow", StepDir(16, 17, 4), As5047(5))
     .jointEncoder(As5600())          // Quadrature, As5047 or As5600
     .pidFollows(JOINT_ENCODER);      // or MOTOR_ENCODER (the default)
```

- `.pidFollows(JOINT_ENCODER)`: the position loop and the following-error
  check use the joint encoder, so the joint ends where it should through any
  backlash. Only for a stepper or DC motor joint, and only after
  `.jointEncoder()`.
- The joint encoder's gear ratio and direction, and which encoder the PID
  follows, come from the hardware profile (`CONFIGURE_JOINT`'s `encoder2` and
  `pid_source`); the sketch's `.pidFollows()` holds only until the app
  connects.
- A servo can have one too (its `pos2` is then a real measurement), and so
  can an ODrive joint: the board reads it, the ODrive keeps its own loop
  (`pid_source: joint` is `NOT_SUPPORTED` there). 🟡 Bench test HT-32.
- It can also go on the driver, as the hardware setup writes it:
  `robot.addJoint("shoulder", StepDir(26, 27, 25).jointEncoder(As5600()), Quadrature(32, 33, 4000));`
  or `ODrive(can, 1).currentLimit(10).jointEncoder(Quadrature(32, 33, 4096))`.
- Built only with `ROBOSIM_DUAL_ENCODER` (on, except on the Arduino Mega).

### `robot.addEncoder(name, encoder)`: a joint with no motor

A passive axis, a measuring wheel, a joint moved by hand: it is measured,
never driven. It is still a channel (in `addJoint()` order) whose motor type
is `none`; Enable is refused with `NO_MOTOR`.

```cpp
robot.addEncoder("wheel", Quadrature(34, 35, 4000));
```

### `Quadrature(a, b, countsPerTurn)`: an A/B encoder

`countsPerTurn` counts all four edges: a 1000-line encoder is `4000`. The
board's internal pull-ups are on (`.noPullups()` turns them off); `.reversed()`
counts the other way. The hardware profile's `cpr` replaces the count.

### `CanBus` and `ODrive(can, nodeId)`: ODrive axes over CAN

```cpp
CanBus can = CanBus::mcp2515(5, 250000, 8000000);  // CS pin, bit/s, crystal (Hz)
// or:      CanBus::twai(5, 4, 250000);             // the ESP32's own CAN: TX, RX, bit/s

void setup() {
  robot.addJoint("joint_1", ODrive(can, 2).currentLimit(10.0));  // CAN node 2, amps
  robot.begin();
}
```

- **MCP2515 module**: the third number is the crystal printed on its metal
  can (8.000 = 8 MHz). A wrong value gives a wrong bit rate and nothing is
  received. Most modules run at **5 V**: put a 1 kΩ / 2 kΩ divider on SO
  (MISO) to protect the ESP32. Needs the **autowp-mcp2515** library.
- **ESP32's own CAN (TWAI)** needs a transceiver: TJA1050, MCP2562 or
  SN65HVD230.
- The ODrive (firmware 0.5.x) runs the motor's loop; the board keeps the
  limits, the watchdog, the faults and STOP ([ADR-0014](adr/0014-odrive-can-channel.md)).
- **Set up the ODrive with odrivetool first**, as in
  [the ESP32 + ODrive board page](boards/esp32-can-odrive.md#set-up-the-odrive-odrivetool):
  the node id, the bit rate, and two **required** safety settings: the
  ODrive's own watchdog (it stops the motor if the ESP32 dies mid-move) and
  `startup_closed_loop_control` off (after a power cut the motor comes back
  off).
- **`.currentLimit(amps)` is required.** At every Enable the board sets the
  ODrive's current limit to it (`Set_Limits`), over the one set in
  odrivetool, so give odrivetool's `motor.config.current_lim` or lower.
  Without it the sketch still runs, but the app's Enable is refused with
  `current limit not set: add .currentLimit(amps) to ODrive(), at most
  odrivetool's`. The speed limit comes from the robot file (× 1.25).
- At start the board gives the ODrive up to 0.25 s to be heard (its
  heartbeat) before it answers the app: Enable needs a drive that answers.
  `robot.update()` doesn't wait meanwhile.
- Gains: the board doesn't know the gains set in odrivetool, so the app's
  PID panel must send `vel_gain` and `vel_integrator_gain` together the first
  time (the board refuses one alone).
- Several ODrives on one bus share the same `can`. One bus per board.

---

## The robot

`robot` is ready-made: you never create it.

| Call | What it does |
|---|---|
| `robot.addJoint(name, driver)` / `(name, driver, encoder)` | Add a joint: the next channel. `false` if it couldn't (see `error()`); `.jointEncoder()` and `.pidFollows()` chain on |
| `robot.addEncoder(name, encoder)` | Add a joint with only an encoder (no motor) |
| `robot.begin()` | Talk to the app over USB at 921600 baud (`robot.begin(115200)` for another speed; the profile's `baud` must match) |
| `robot.begin(Serial2, baud)` | Over another serial port |
| `robot.beginWiFi(ssid, password)` | Over Wi-Fi, TCP port 5757 (`beginWiFi(ssid, password, port)`) |
| `robot.update()` | In `loop()`, as often as possible |
| `robot.setEstopPin(pin)` | An E-stop input, before `begin()`: a normally closed switch to GND, so a broken wire stops too |
| `robot.joint(0)`, `robot.joint("base")` | Read a joint from your own code (below) |
| `robot.jointCount()`, `robot.started()` | How many joints; whether it runs |
| `robot.ok()`, `robot.error()` | Whether it can start, and why not |

**Reading a joint** (your own code, e.g. to light an LED):

| On `robot.joint(...)` | Value |
|---|---|
| `.position()`, `.positionDegrees()` | Measured position **at the motor shaft** (rad, degrees) |
| `.velocity()` | Measured speed at the motor shaft (rad/s) |
| `.enabled()` | The app enabled it |
| `.fault()` | `""`, or the latched fault: `"LIMIT"`, `"WATCHDOG"`, `"DRIVER"`… |
| `.name()`, `.channel()`, `.exists()` | Its name, its channel number; `false` for a name nobody added |

The sketch reads; only the app moves the motors. That keeps every move behind
the same limit, watchdog and STOP checks.

**Printing your own messages:** start each line with `# `
(`Serial.println("# hello")`). The app shows such lines in its log; other
text on the USB link would be dropped as noise.

---

## Where the gear ratio and the limits go

Not in the sketch. They live on the computer, in **one place**, so the
sketch and the robot can never disagree:

```yaml
# the hardware profile (docs/HARDWARE_ABSTRACTION.md §5)
devices:
  - name: bench
    transport: {type: serial, port: auto, baud: 921600}
    channels:
      - ch: 0
        motor: {type: odrive_can, node_id: 2}
        encoder: {type: odrive}
mapping:
  joint_1: {device: bench, channel: 0, gear_ratio: 100, direction: 1, zero_offset: "0deg"}
```

Keep the profile's `node_id` the same as the sketch's `ODrive(can, 2)`: the
board drives the node id in the sketch, and refuses a profile whose
`node_id` differs (`CONFIGURE_JOINT` → `NACK CONFIG`, naming both). The joint
limits (range, speed, acceleration) come from the robot file. When the app
connects it sends them to the board (`CONFIGURE_JOINT`), already
converted through the gear ratio; the board then refuses anything outside
them ([SAFETY.md](SAFETY.md)).

The motor and encoder `type` each driver reports:

| Sketch | `motor.type` | `encoder.type` | Settings the profile may send |
|---|---|---|---|
| `StepDir(...)` | `stepper_open_loop` | `step_count` | `steps_per_rev`, `microsteps` |
| `StepDir(...)` + `Quadrature(...)` | `stepper_closed_loop` | `quadrature` | `steps_per_rev`, `microsteps`, `cpr` |
| `PwmHBridge(...)` + `Quadrature(...)` | `dc` | `quadrature` | `cpr` |
| `StepDir(...)` + `As5047(...)` / `As5600()` | `stepper_closed_loop` | `as5047_spi` / `as5600` | `steps_per_rev`, `microsteps` (`cpr` for `as5047_spi`: accepted, the SPI angle is always 14 bits) |
| `PwmHBridge(...)` or `PwmHBridge::inIn(...)` + `As5047(...)` / `As5600()` | `dc` | `as5047_spi` / `as5600` | (`cpr` for `as5047_spi`, as above) |
| `Servo(...)` | `rc_servo` | `commanded` | `min_us`, `max_us`, `range`, `park` |
| `robot.addEncoder(name, enc)` | `none` | `quadrature` / `as5047_spi` / `as5600` | `cpr` (quadrature) |
| `ODrive(...)` | `odrive_can` | `odrive` | the ODrive channel's (ADR-0014) |

A joint with `.jointEncoder(...)` also lists `encoder2` (that encoder's type)
and the telemetry field `pos2` in `CAPABILITIES`, and the board lists the
feature `dual_encoder`. Every ESP32 sketch lists `get_gains` and `test_move`
([DEVICE_PROTOCOL.md](DEVICE_PROTOCOL.md)).

Stepper, DC motor and ODrive channels offer live gain tuning in the app (PID
panel): `kp`, `ki`, `kd`, `i_max`, or the ODrive's `pos_gain`, `vel_gain`,
`vel_integrator_gain`. A servo has its own loop and an encoder-only joint
none: they list no gains.

---

## Safety

- Motors start **off**, and only the app's Enable powers them.
- **Watchdog:** no message from the app for 250 ms (cable pulled, app
  closed, laptop asleep) → every enabled motor stops.
- **STOP** in the app stops every motor at once. An ODrive axis goes to IDLE
  (no torque): a joint carrying a load can drop.
- **E-stop:** a real one must cut motor power in hardware; `setEstopPin()`
  lets the board see it too ([SAFETY.md](SAFETY.md)).
- **RC servos** get no pulses while disabled, and jump to their park angle
  at Enable. Their power comes from their own supply, never from the board.
- **Wi-Fi:** anyone on the network can connect (protocol v0 has no
  password). Use a network you trust; keep the password in
  `wifi_secrets.h`, which git ignores.
- The board refuses every target outside the limits the app sent, and
  latches a fault (`LIMIT`, `FOLLOWING_ERROR`, `ENCODER`, `DRIVER`…) that
  needs Clear fault and Enable again.

---

## Coming from DCLabRobot

`RoboSim.h` keeps DCLabRobot's names where the meaning is the same. The big
difference: **the gear ratio, limits and direction move to the computer.**

| DCLabRobot 0.2 | RoboSim.h | Note |
|---|---|---|
| `#include <DCLabRobot.h>` | `#include <RoboSim.h>` | No ArduinoJson needed |
| `robot.begin(115200);` | `robot.begin();` | 921600 baud by default; `robot.begin(115200)` works if the profile says 115200 |
| `CanBus can(5, 4, 500000);` | `CanBus can = CanBus::twai(5, 4, 500000);` | |
| `CanBus::mcp2515(5, 250000, 8000000)` | the same | |
| `ODriveMotor base(can, 0);` + `robot.addJoint("base", base)` | `robot.addJoint("base", ODrive(can, 0).currentLimit(8.0));` | The current limit is required (odrivetool's or lower) |
| `.gearRatio(100)` | `gear_ratio: 100` in the profile's mapping | One place for it |
| `.limitsDegrees(-90, 90)`, `.maxVelocity(...)` | the robot file's joint limits | Sent to the board on connect |
| `Joint::reversed()` | `direction: -1` in the mapping | `StepDir(...).reversed()` is for a motor wired backwards |
| `Encoder::quadrature(32, 33, 4000)` | `Quadrature(32, 33, 4000)` | Given as the joint's encoder |
| `robot.addEncoder("j", enc)` | `robot.addEncoder("j", Quadrature(...))` | An encoder-only joint (motor `none`) |
| `Encoder::as5047(cs)`, `Encoder::as5600()` | `As5047(cs)`, `As5600()` | |
| `robot.addJoint("j", motor, jointEncoder)` | `robot.addJoint("j", ...).jointEncoder(enc)` | A second encoder, on the joint |
| `ServoMotor(pin, ...)` | `Servo(pin, min_us, max_us, range_deg)` | |
| `robot.update();` | `robot.update();` | |
| `robot.joint(i)`, `robot.joint("name")` | the same | Returns a joint that may not `exists()`, never a null pointer |
| `joint.position()` | `robot.joint("j").position()` | At the **motor** shaft; the app applies the gear ratio |
| `robot.setTelemetryRate(hz)` | the app sets it | |
| `robot.enableAll()`, `disableAll()` | the app's Enable and STOP | The sketch never moves motors on its own |
| `robot.log("...")` | `Serial.println("# ...")` | |
| 500 ms host timeout | 250 ms watchdog | Reported in `CAPABILITIES` |
| "configure on the website" (Option A) | ✅ Phase 6 | The robot editor's Hardware tab generates the sketch ([HARDWARE_SETUP.md](HARDWARE_SETUP.md)) |

---

## Under the hood

For contributors. The API is a thin builder over the `RoboSimDevice` library
([HARDWARE_ABSTRACTION.md §6](HARDWARE_ABSTRACTION.md)): it turns each
`addJoint` into a `Channel` (or an `ODriveChannel`) with its drivers, adds it
to a `RoboSimDevice`, and runs it. The protocol, limits, watchdog and faults
are the library's, unchanged.

| File (`firmware/lib/RoboSimDevice/src/`) | Role |
|---|---|
| `RoboSim.h` | The one include: the global `robot`, `using namespace robosim::easy` |
| `easy/Drivers.h` | `StepDir`, `PwmHBridge`, `Quadrature`, `As5047`, `As5600`, `Servo`, `CanBus`, `ODrive`, `EncoderSpec`, `PidFollows`: plain values |
| `easy/Robot.{h,cpp}` | `Robot`, `Joint`, `JointSetup`: the joint slots, start, `update()`, reads under the board lock |
| `easy/Parts.{h,cpp}` | A joint's driver objects (`EncoderBox`: any encoder, in place); CONFIGURE_JOINT's driver settings; the pin checks |
| `easy/PlatformEsp32.cpp` | ESP32: `StepDirMotor`, `QuadratureEncoder`, `As5047Encoder`, `As5600Encoder`, `PwmHBridgeMotor`, `HobbyServoMotor`, `Esp32Board` and its 1 kHz task |
| `easy/PlatformNative.cpp` | The PC: `SimMotor` + `SimEncoder` (or a simulated magnetic encoder) for every driver, a recording servo; ticks run in `update()` |
| `channel/ServoMotorBase.h`, `channel/AbsoluteEncoderBase.h` | The servo's and the magnetic encoders' board-independent logic (pulse widths; turn counting, health), shared with `native_device` |
| `boards/esp32/{HobbyServoMotor,As5047Encoder,As5600Encoder}` | Their ESP32 drivers: LEDC 50 Hz; SPI mode 1 at 4 MHz; I2C at 400 kHz with a 2 ms timeout |
| `easy/ODriveBinding.{h,cpp}` | `CanBus` → `TwaiCanBus` / `Mcp2515CanBus` (`SimCanBus` on the PC), `ODrive` → `ODriveChannel` (+ `SimODrive` on the PC) |
| `easy/StepCountEncoder.h` | The open-loop stepper's position: the steps sent |
| `easy/WiFiLink.h` | `beginWiFi()`: `TcpServerTransport` on `WiFiServer`, the `# wifi:` lines |

- **No heap.** Every joint is built with placement new in a fixed slot of the
  `Robot` (`ROBOSIM_MAX_CHANNELS` slots of `ROBOSIM_EASY_JOINT_BYTES`, 1024 by
  default; `ROBOSIM_EASY_MAX_CAN_BUSES` bus slots, 1 by default). A native
  test counts `operator new` and `malloc` during a sketch's `setup()` and a
  whole session after it: zero. (The Wi-Fi stack allocates its own buffers;
  that is the ESP32 core's.)
- **Threads (ESP32).** `update()` runs `poll()` on the Arduino loop task;
  the control ticks run in `Esp32Board`'s task (core 1, priority 10). `Joint`
  reads take the board lock.
- **Tests:** `pio test -e native -d firmware -f test_easy`. The example
  sketches are compiled into the test, each with its own `robot`, on a fake
  serial port and a board with a settable clock.
- **Build the example for an ESP32:** `pio run -e esp32_easy_example -d firmware`
  (it builds `01_ODriveCAN`; compile only, never flashed by an agent).
  Another example, e.g. `04_RCServo`, without an env of its own:
  `pio ci --board esp32dev -O "platform=espressif32@9.0.0" -O "build_unflags=-std=gnu++11 -std=gnu++14" -O "build_flags=-std=gnu++17" --lib firmware/lib/RoboSimDevice firmware/lib/RoboSimDevice/examples/04_RCServo/04_RCServo.ino`.
- **The sketch on the PC:** `pio run -e native_easy -d firmware` builds
  `01_ODriveCAN`, unchanged, as a PC program (`firmware/src/native_easy/`): a
  `SimCanBus` with a `SimODrive` on node 2, served on a pseudo-terminal
  (`--pty`) or TCP (`--tcp [HOST:]PORT`); it prints the port or address
  first. `backend/tests/test_firmware_easy.py` runs `robotic-simulator
  conformance` against it at both levels, over both links, as against a
  board (CI: `firmware.yml`). Without PlatformIO it is skipped.

### Follow-ups

- 🔮 **A `gear_ratio` hint in `CAPABILITIES`** (each channel's `settings`), so
  the app could suggest the mapping's gear ratio from the sketch. It changes
  the device protocol, so it needs its own ADR first.
