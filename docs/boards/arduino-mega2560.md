# Arduino Mega 2560 (example port)

> Status: 🟡 **builds, not flashed yet.** The firmware compiles for this board
> (`arduino_mega2560`, checked by CI, RAM within its 75 % budget). Nobody has
> run it on a real board: the bench tests below are the owner's
> ([HARDWARE_TESTS.md](../HARDWARE_TESTS.md)). The wiring is an **example**,
> not the owner's robot.

This page is for you if you have an Arduino Mega 2560, an H-bridge motor
driver and one or two DC gearmotors with encoders, and you want them to show
up in the simulator as real joints.

## What the board is

The **Arduino Mega 2560** is the big classic Arduino: an **ATmega2560**, an
8-bit AVR at 16 MHz with **8 KB of RAM** and 256 KB of flash. It has 54
digital pins, 6 of them with external interrupts, and a USB-serial chip
(an ATmega16U2 on genuine boards, often a CH340 on clones).

The port uses the **plain Arduino API** (`digitalWrite`, `analogWrite`,
`attachInterrupt`, `micros`), so the same code builds on other
Arduino-compatible boards. Only the control tick uses one AVR timer (Timer1),
with a portable fallback.

### Why not an Arduino Uno?

**An Uno can't run protocol v0.** It has 2 KB of RAM in all. The protocol's
fixed parts need more than that on their own, before any channel exists:

| Part | RAM | Can it shrink? |
|---|---|---|
| The JSON line decoder | about 1.7 KB | No: a line can be 512 bytes of JSON ([DEVICE_PROTOCOL.md §2](../DEVICE_PROTOCOL.md)) |
| The encoder for replies and telemetry | about 0.5 KB | No |
| One received message waiting for `poll()` | about 520 B | Only down to 1 message |
| **Total, at the smallest settings** | **about 2.7 KB** | |

So an Uno is over its whole RAM before the stack, the serial buffers or a
single channel. The Mega has 8 KB: with a receive queue of 4 and 2 channels
the firmware uses about 6.1 KB of static data (74.8 %), and the rest is the
stack. A future binary protocol (Phase 5, only if needed) could fit smaller
boards; v0 doesn't.

## What you need

| Part | Example | Notes |
|---|---|---|
| Board | Arduino Mega 2560 (genuine or clone) | |
| Motor driver | An **L298N** dual H-bridge module | A **TB6612FNG** works the same way (PWMA = ENA, AIN1 = IN1, AIN2 = IN2, STBY to 5 V) and wastes less power |
| Motors | Two 12 V DC gearmotors with a Hall encoder, e.g. **JGB37-520**, 30:1 | 11 pulses per channel per motor turn |
| Motor supply | 12 V, enough for both motors' stall current | Never powers the Mega's 5 V pin directly |
| E-stop | A latching mushroom switch with **two** contacts | One cuts the motor supply, one (normally closed) goes to the board |

The firmware's settings for these parts are in
[`firmware/src/arduino_mega2560/board_config.h`](../../firmware/src/arduino_mega2560/board_config.h).
Check the encoder's pulses per turn and the gearbox ratio against yours:
`kEncoderCpr` is counts per **output-shaft** turn after x4, here
11 × 4 × 30 = **1320**.

## Wiring

> **EXAMPLE WIRING.** Every pin below is marked `EXAMPLE WIRING` in
> `board_config.h`. If you change one, keep these rules: encoder pins must be
> **interrupt pins** (on the Mega: 2, 3, 18, 19, 20, 21), and the PWM pins
> must not be **11 or 12** (Timer1 runs the control loop).

| Signal | Mega pin | Goes to | Notes |
|---|---|---|---|
| Motor A PWM | **6** | L298N `ENA` (jumper removed) | ~490 Hz PWM (Timer4) |
| Motor A IN1 / IN2 | **22 / 23** | L298N `IN1` / `IN2` | Direction |
| Motor B PWM | **7** | L298N `ENB` (jumper removed) | ~490 Hz PWM (Timer4) |
| Motor B IN1 / IN2 | **24 / 25** | L298N `IN3` / `IN4` | Direction |
| Encoder 0 A / B | **2 / 3** | motor A's encoder A / B | INT4 / INT5 |
| Encoder 1 A / B | **18 / 19** | motor B's encoder A / B | INT3 / INT2 (so `Serial1` is unused) |
| E-stop | **30** | E-stop **normally closed** contact, other side to GND | Input with pull-up |
| Encoder power | 5V | both encoders' `VCC` | The Hall sensors run at 5 V |
| Ground | GND | L298N GND, encoders' GND, E-stop | **One common ground** with the motor supply's minus |
| Host link | USB | the PC | Pins 0 and 1 are the same serial port: wire nothing to them |
| Bus voltage (optional) | A0 | a divider from the 12 V | Not used in the example (`kVbusPin = -1`) |

```mermaid
flowchart LR
    PC["PC: Robotic_Simulator"] -- "USB (500,000 baud)" --> MEGA["Arduino Mega 2560"]
    MEGA -- "6 PWM · 22/23 dir" --> HB["L298N<br/>dual H-bridge"]
    MEGA -- "7 PWM · 24/25 dir" --> HB
    HB --> MA["Gearmotor A"]
    HB --> MB["Gearmotor B"]
    MA --- EA["Encoder A"]
    MB --- EB["Encoder B"]
    EA -- "2 · 3" --> MEGA
    EB -- "18 · 19" --> MEGA
    ESTOP["E-stop<br/>NC contact"] -- "30 to GND" --> MEGA
    ESTOP -. "main contact cuts" .-> PSU["12 V motor supply"]
    PSU --> HB
```

A few rules that keep you safe:

- **Motor supply off until the sketch runs.** Between reset and `setup()` the
  Mega's pins are floating inputs, and an L298N module's inputs have no
  pull-downs, so a motor could twitch. Switch the 12 V on only after the board
  is running, and off before you upload ([SAFETY.md](../SAFETY.md) rule 1).
  With a TB6612FNG, wire `STBY` to a pin (`kMotor0EnPin`) with a pull-down,
  and the firmware holds it off until enabled.
- **Disabled means coasting.** With no enable pin, "disabled" is duty 0 and
  both bridge inputs low: the motor is unpowered and can be turned by hand or
  by gravity. Don't rely on it to hold a load.
- **The L298N's 5 V regulator.** If the module's 5 V jumper is fitted and its
  supply is 12 V, its `5V` terminal is an output. Don't connect it to the
  Mega's 5 V while the Mega is on USB.

### The E-stop

The E-stop is **fail-safe**, exactly like the other ports':

- Wire a **normally closed (NC)** contact of the E-stop between **pin 30** and
  **GND**. The firmware turns on the pin's pull-up.
- Running: the contact is closed, the pin reads LOW.
- Pressed, **or a wire broken or unplugged**: the pin reads HIGH, and the
  board reports `ESTOP` and refuses to enable. A broken wire must stop the
  robot, never hide a pressed button.
- With nothing wired to pin 30, the board always reports `ESTOP`. That's on
  purpose.
- The switch's **main contact must cut the motor supply** in hardware
  ([SAFETY.md §1](../SAFETY.md#1-layers-of-protection)). The firmware's
  `ESTOP` is the report, not the brake.

## Reduced settings for 8 KB of RAM

The Mega builds the same library as every other board, with smaller
compile-time sizes ([`config.h`](../../firmware/lib/RoboSimDevice/src/config.h),
set in `platformio.ini`):

| Setting | Mega | Other boards | What it means for you |
|---|---|---|---|
| Receive queue | **4** messages | 64 | Fine for the app. A burst of more than 4 messages in one `poll()` gets its oldest handled before a `STOP` that comes after them; `STOP` itself never waits in the queue |
| Channels | **2** | up to 7 | Two joints per Mega |
| Telemetry fields | **5** | 16 | Each field once, which is all the app asks for |
| Telemetry rate | **≤ 100 Hz** | up to 500 Hz | `CAPABILITIES` says so; the app asks for no more |
| Control loop | **500 Hz** | 1 kHz | A software floating-point PID on an 8-bit CPU; `CAPABILITIES` reports it as `max_rate_hz` |

The NACK and fault texts live in flash on AVR (`ROBOSIM_TEXTS_IN_FLASH`), so
they cost no RAM; the texts on the wire are the same.

## Build

Building only compiles; nothing is sent to a board. Agents and CI do this:

```bash
pio run -e arduino_mega2560 -d firmware
```

It ends with the memory used, **74.8 % of the RAM** (6,128 of 8,192 bytes,
under the 75 % budget CI checks; the other 2 KB are the stack) and **19.8 %
of the flash** (50,290 of 253,952 bytes).

## Flash (the owner only)

> **Agents never flash a board.** Flashing is the owner's bench step, with the
> **motor supply off** ([HARDWARE_TESTS.md](../HARDWARE_TESTS.md#-the-one-rule)).

With the Mega on USB and the 12 V off:

```bash
pio run -e arduino_mega2560 -d firmware -t upload
```

PlatformIO finds the port and uses the Mega's bootloader; nothing to press.
On Linux, a clone with a CH340 shows up as `/dev/ttyUSB0`, a genuine board as
`/dev/ttyACM0`.

### Give each board its own `uid`

The ATmega2560 has no factory serial number. The firmware reports the `uid`
stored in the **EEPROM** at address 0 (1 to 16 characters of
`0-9 A-Z a-z _ -`, then a 0 byte), or else `kUid` from `board_config.h`
(`mega-0001`). With two Megas on one PC, give them different ids: change
`kUid` before you flash the second one, or write the EEPROM once with a tiny
sketch.

### Opening the port resets the Mega

Like an Uno, a Mega **restarts when the port is opened** (the DTR line). Its
bootloader then waits about a second for an upload before the firmware
starts, and a byte that arrives in that second keeps it in the bootloader
longer. So after opening the port the host should wait about **1.5 s**
before its first `HELLO`. The firmware itself is ready a few milliseconds
after it starts, and answers `HELLO` from the end of `setup()`.

> **Known gap.** The app doesn't wait yet: it sends `HELLO` right after
> opening a serial port ([HARDWARE_ABSTRACTION.md §3](../HARDWARE_ABSTRACTION.md)
> lists the wait as a bench follow-up). On a Mega the first connect may time
> out. Until the app gets that wait, a **10 µF capacitor between `RESET` and
> `GND`** stops the reset on open (remove it to upload), and the board then
> answers at once.

### Baud rate

The firmware runs at **500,000 baud**, which a 16 MHz AVR makes exactly
(115,200 is 2 % off, and too slow for 100 Hz telemetry). Set `baud: 500000`
in the hardware profile. A genuine Mega's 16U2 also gives exactly 500,000
when the host asks for 460,800, for systems that only offer the standard
rates.

### A hardware profile for the app

The app needs a hardware profile for this board. Until one ships, copy
[`profiles/placeholder_esp32.yaml`](../../profiles/placeholder_esp32.yaml) and
change:

- `match_vid_pid: "2341:0042"` for a genuine Mega 2560 R3 (a CH340 clone is
  `1A86:7523`), or set `port:`;
- `baud: 500000`;
- each channel: `motor: {type: dc}` and `encoder: {type: quadrature, cpr: 1320}`
  (your encoder's value), and a second channel `ch: 1` if you wire motor B;
- `pid`: start from `kp: 4`, `ki: 0`, `kd: 0`. The controller's output is an
  effort from −1 to 1, so `kp` is effort per radian of error (full power at
  0.25 rad). The steppers' default gains are far too high for a DC motor.

## Bench tests that apply

Run them in order, with the setup from
[HARDWARE_TESTS.md "Before you start"](../HARDWARE_TESTS.md#-before-you-start)
(gearmotor off the mechanism, E-stop in reach). Where a test says
`esp32_placeholder`, use `arduino_mega2560`. A DC motor has no current limit
setting on an L298N: use a small motor and a supply with a current limit for
the first tests.

| ID | Test | Applies? |
|---|---|---|
| HT-1 | Connect, `HELLO_ACK` (`device: robosim-mega`, `board: arduino-mega2560`, the `uid` you set) and `CAPABILITIES` (2 channels, motor `dc`, encoder `quadrature`, `max_telemetry_hz` 100) | ✅ yes |
| HT-2 | Jog ±5°: direction and scale | ✅ yes, on each channel |
| HT-3 | Pull USB while moving: motion stops within `watchdog_ms`, `WATCHDOG` latched | ✅ yes, with one twist: the Mega is powered by that USB cable, so pulling it turns the board off (and the motor coasts). To test the watchdog itself, power the Mega from 7–12 V on the barrel jack or `VIN`, so only the link is cut |
| HT-4 | Block the motor: `FOLLOWING_ERROR` | ✅ yes |
| HT-5 | Press the physical E-stop: power cut, `ESTOP` reported | ✅ yes (pin 30 wiring above) |
| HT-6 | The 3D robot follows the real encoder | ✅ yes |
| HT-7 | Over Wi-Fi | ❌ no: this board has no Wi-Fi |
| HT-8 | `robotic-simulator conformance --serial PORT` at level `protocol` passes | ✅ yes (once the conformance tool is merged) |
| HT-9 | The same at level `motion`, motor off the mechanism, E-stop in reach | ✅ yes, after HT-8 |

While you run them, also note the control loop's timing: the tick time and
interrupt costs below are **estimates**, not yet measured on a board.

Record each result as in HARDWARE_TESTS.md, with the board's name:
`HW_OK HT-1 arduino-mega2560`, or `HW_FAIL HT-3 arduino-mega2560 <what you saw>`.

## How the port works (for the curious)

The code is in
[`firmware/lib/RoboSimDevice/src/boards/arduino/`](../../firmware/lib/RoboSimDevice/src/boards/arduino/).

| Part | Class | How |
|---|---|---|
| Board | `ArduinoBoard` | `micros()` extended to 64 bits, the `uid` from EEPROM or a constant, the E-stop input, and the **control tick from the Timer1 interrupt** |
| Motor | `PwmHBridgeMotor` | `analogWrite` duty on the PWM pin, direction on IN1/IN2 (or one DIR pin). A small deadband (5 %) means "off", so the motor doesn't hum at the target. Starts disabled |
| Encoder | `InterruptQuadratureEncoder` | Both pins interrupt on every edge (x4 decoding through a lookup table); a missed edge is counted, not guessed |
| Settings | `DcQuadratureSettings` | Applies `CONFIGURE_JOINT`'s `motor: {type: dc}` and `encoder: {type: quadrature, cpr}`; refuses anything else |
| Link | `StreamTransport` | The protocol over `Serial` (shared with the ESP32 port: it is plain Arduino) |

**Two contexts on one core.** `loop()` runs `poll()` (the protocol, the
watchdog, telemetry). The Timer1 interrupt runs `controlTick()` 500 times a
second, with interrupts turned back on so the encoder and serial interrupts
keep running during a tick. Taking the board lock from `loop()` masks only
the Timer1 interrupt. A tick that runs too long skips the next one rather
than running back to back, so `loop()`, and with it the watchdog, always gets
the CPU.

**Time budget (estimates).** A tick of two channels (encoders, trajectory,
PID in software floating point) is estimated at about 0.5 ms, so 500 Hz
leaves about half the CPU to the protocol. One encoder edge costs about 5 µs;
two encoders at 7,000 edges/s each would take about 7 % of the CPU.
`ArduinoBoard::controlStats()` measures the real tick time and overruns on
the board.

**On other Arduino boards.** Without an AVR Timer1 (or with
`-D ROBOSIM_ARDUINO_CONTROL_IN_LOOP=1`), `pollControl()` in `loop()` runs the
tick when it is due. That works anywhere, but the tick's timing then depends
on how long `poll()` takes. Any board you port to still needs enough RAM for
the protocol (see "Why not an Arduino Uno?").

## If something goes wrong

| What you see | Likely cause |
|---|---|
| The app finds no answer to `HELLO` | Wrong port or baud rate (500,000), a serial monitor still open, or the app spoke during the bootloader's first second (see "Opening the port resets the Mega") |
| The board always says `ESTOP` | Nothing on pin 30, or the E-stop's NC contact is open. That's the fail-safe working |
| `NACK CONFIG` when the profile is applied | A motor or encoder type other than `dc` / `quadrature`, or a typo in a key: the port refuses what it doesn't know |
| The motor hums but doesn't turn | Effort under the deadband, or too little `kp` |
| The joint moves the wrong way | Set `kMotor0Invert` (motor) or `kEncoderInvert` (encoder) in `board_config.h`, or `direction` in the profile |
| `ENCODER` fault as soon as the motor moves | Encoder noise or wiring: check A/B, the common ground and the 5 V supply |
| `FOLLOWING_ERROR` on the first move | The encoder counts the other way from the motor: flip `kEncoderInvert` or the motor's invert |
| The joint oscillates around the target | `kp` too high for this motor: lower it in the profile's `pid` |
