# STM32 Nucleo-F446RE (reference port)

> Status: 🟡 **builds, not flashed yet.** The firmware compiles for this board
> (`stm32_nucleo_f446re`, checked by CI). Nobody has run it on a real board:
> the bench tests below are the owner's ([HARDWARE_TESTS.md](../HARDWARE_TESTS.md)).
> The wiring is an **example**, not the owner's PCB.

This page is for you if you have a Nucleo-F446RE, a step/dir stepper driver
and a stepper motor with an encoder, and you want them to show up in the
simulator as one real joint.

## What the board is

The **Nucleo-F446RE** is ST's low-cost development board for the
**STM32F446RE** microcontroller: an Arm Cortex-M4 with a floating-point unit
at 180 MHz, 128 KB of RAM and 512 KB of flash. It has Arduino-style headers
(D0–D15, A0–A5) and ST's longer "morpho" headers on both sides.

The board carries its own programmer, the **ST-LINK**, on the top part. The
one USB cable powers the board, flashes it, and gives you a serial port (the
ST-LINK's *virtual COM port*, `/dev/ttyACM0` on Linux, `COMn` on Windows).
The firmware talks to the simulator over that port, at **921600 baud**.

Why this board for the STM32 family: it's cheap and common, and its timers
do the hard real-time work in hardware. One timer makes the step pulses, one
counts the encoder, and the CPU only runs the control loop once a millisecond.

## What you need

| Part | Example | Notes |
|---|---|---|
| Board | Nucleo-F446RE | Any Nucleo-64 with an F446RE |
| Stepper driver | TMC2209 (in step/dir mode) or A4988 | Logic supply at **3.3 V** |
| Motor | A 1.8° NEMA 17 (200 steps/rev) | Driver current limit set **low** for the first tests |
| Encoder | An incremental A/B (quadrature) encoder, 1000 lines | Open-collector outputs, or 3.3 V push-pull |
| E-stop | A latching mushroom switch with **two** contacts | One cuts motor power, one (normally closed) goes to the board |
| Resistor | 10 kΩ | Holds the driver's EN pin **off** while the board boots |

The firmware's settings for these parts are in
[`firmware/src/stm32_nucleo_f446re/board_config.h`](../../firmware/src/stm32_nucleo_f446re/board_config.h).
Values that come from a part's datasheet are marked `EXAMPLE PART`: check
them against yours (maximum step rate, microsteps, encoder lines).

## Wiring

> **EXAMPLE WIRING.** These pins are a suggestion that fits the F446's timers
> (each pin's alternate function, from the datasheet). Every one is marked
> `EXAMPLE WIRING` in `board_config.h`. If you change a pin, change it there,
> and keep STEP on a 32-bit timer channel and the encoder on channels 1 and 2
> of one timer (the comments say which).

| Signal | STM32 pin | Header pin | Goes to | Why this pin |
|---|---|---|---|---|
| STEP | **PB10** | D6 | driver `STEP` | TIM2 channel 3: a 32-bit timer makes the pulses |
| DIR | **PA8** | D7 | driver `DIR` | Plain output |
| EN | **PA9** | D8 | driver `EN` (and a 10 kΩ pull-up to the driver's logic supply) | Plain output, active low |
| Encoder A | **PB4** | D5 | encoder `A` | TIM3 channel 1 (encoder mode) |
| Encoder B | **PB5** | D4 | encoder `B` | TIM3 channel 2 (encoder mode) |
| E-stop | **PA10** | D2 | E-stop **normally closed** contact, other side to GND | Plain input with pull-up |
| Logic supply | 3V3 | CN6 `3V3` | driver logic supply (`VIO` on a TMC2209, `VDD` on an A4988) | Logic levels match the STM32's 3.3 V |
| Ground | GND | CN6 `GND` | driver logic GND, encoder GND, E-stop | One common ground |
| Encoder power | 3V3 (or 5V) | CN6 | encoder `VCC` | Per the encoder's datasheet |
| Host link | PA2 / PA3 | (on the board) | ST-LINK virtual COM port | Fixed by the board: just the USB cable |

```mermaid
flowchart LR
    PC["PC: Robotic_Simulator"] -- "USB (ST-LINK COM port, 921600 baud)" --> NUC["Nucleo-F446RE"]
    NUC -- "PB10 STEP · PA8 DIR · PA9 EN" --> DRV["Stepper driver<br/>(TMC2209 / A4988)"]
    DRV --> MOT["Stepper motor"]
    MOT --- ENC["A/B encoder<br/>on the shaft"]
    ENC -- "PB4 A · PB5 B" --> NUC
    ESTOP["E-stop<br/>NC contact"] -- "PA10 to GND" --> NUC
    ESTOP -. "second contact cuts" .-> PSU["Motor power supply"]
    PSU --> DRV
```

A few rules that keep you safe:

- **The EN pull-up resistor.** From power-on until the firmware's `setup()`
  runs, the STM32's pins float. Only the 10 kΩ resistor from EN to the
  driver's logic supply keeps the driver unpowered then
  ([SAFETY.md](../SAFETY.md) rule 1). The firmware then drives EN off itself
  before anything else.
- **Encoder voltage.** The STM32 runs at 3.3 V. Use an encoder with
  open-collector outputs (the firmware turns on the internal pull-ups to
  3.3 V; 4.7 kΩ external pull-ups to 3V3 are better), or one that runs at
  3.3 V.
- **Motor supply.** The driver's motor supply (12–24 V) never touches the
  Nucleo. Only the logic supply and the signals do.

### The E-stop

The E-stop is **fail-safe**, exactly like the ESP32 port's:

- Wire a **normally closed (NC)** contact of the E-stop between **PA10 (D2)**
  and **GND**. The firmware turns on the pin's pull-up.
- Running: the contact is closed, the pin reads LOW.
- Pressed, **or a wire broken or unplugged**: the pin reads HIGH, and the
  board reports `ESTOP` and refuses to enable. A broken wire must stop the
  robot, never hide a pressed button.
- With nothing wired to PA10, the board always reports `ESTOP`. That's on
  purpose.
- The switch's **second contact must cut the motor supply** in hardware
  ([SAFETY.md §1](../SAFETY.md#1-layers-of-protection)). The firmware's
  `ESTOP` is the report, not the brake.
- Don't use the Nucleo's blue **USER** button (PC13) as an E-stop: it is
  normally open, so a broken wire would go unnoticed.

## Build

Building only compiles; nothing is sent to a board. Agents and CI do this:

```bash
pio run -e stm32_nucleo_f446re -d firmware
```

It ends with the memory used, about **36.5 % of the RAM** (47,884 of
131,072 bytes; most of it is the device's 64-message receive queue and the
4 KB serial buffers) and **12.7 % of the flash** (66,384 of 524,288 bytes).
The first build downloads the STM32 toolchain and the Arduino core, which
takes a few minutes.

## Flash (the owner only)

> **Agents never flash a board.** Flashing is the owner's bench step, with the
> **motor supply off** ([HARDWARE_TESTS.md](../HARDWARE_TESTS.md#-the-one-rule)).

With the Nucleo on USB and the motor supply off:

```bash
pio run -e stm32_nucleo_f446re -d firmware -t upload
```

PlatformIO uses the on-board ST-LINK; you don't need to pick a port or press
a button. On Linux, if it says it can't open the ST-LINK, install
[PlatformIO's udev rules](https://docs.platformio.org/en/latest/core/installation/udev-rules.html)
once and plug the board in again.

Another way, with no tools at all: the Nucleo also shows up as a USB drive
called `NODE_F446RE`. Copy `firmware/.pio/build/stm32_nucleo_f446re/firmware.bin`
onto it; the board flashes itself and restarts.

After a reset the board prints one debug line,
`# robosim-stm32 nucleo-f446re booting`, and then waits silently: it only
talks when the app speaks first. Close any serial monitor before you connect
the app, or the port is busy.

### A hardware profile for the app

The app needs a hardware profile that says which port and which motor this
is. Until one ships for this board, copy
[`profiles/placeholder_esp32.yaml`](../../profiles/placeholder_esp32.yaml) and
change two things:

- `match_vid_pid: "0483:374B"`: the Nucleo-F446RE's ST-LINK/V2-1 (or set
  `port:` to your port, e.g. `/dev/ttyACM0`);
- `steps_per_rev`, `microsteps` and `cpr`: the same values as in
  `board_config.h`.

## Bench tests that apply

Run them in order, with the setup from
[HARDWARE_TESTS.md "Before you start"](../HARDWARE_TESTS.md#-before-you-start)
(current limit low, motor off the mechanism, E-stop in reach). Where a test
says `esp32_placeholder`, use `stm32_nucleo_f446re`.

| ID | Test | Applies? |
|---|---|---|
| HT-1 | Connect, `HELLO_ACK` (`device: robosim-stm32`, `board: nucleo-f446re`, a 24-digit `uid`) and `CAPABILITIES` | ✅ yes |
| HT-2 | Jog ±5°: direction and scale | ✅ yes |
| HT-3 | Pull USB while moving: motion stops within `watchdog_ms`, `WATCHDOG` latched | ✅ yes, with one twist: the Nucleo is powered by that USB cable, so pulling it turns the whole board off (its pins float, and the EN pull-up switches the driver off). To test the watchdog itself, power the Nucleo from an external 5 V on `E5V` (jumper JP5 on `E5V`), so only the link is cut |
| HT-4 | Block the motor at low current: `FOLLOWING_ERROR` | ✅ yes |
| HT-5 | Press the physical E-stop: power cut, `ESTOP` reported | ✅ yes (PA10 wiring above) |
| HT-6 | The 3D robot follows the real encoder | ✅ yes |
| HT-7 | Over Wi-Fi | ❌ no: this board has no Wi-Fi |
| HT-8 | `robotic-simulator conformance --serial PORT` at level `protocol` passes | ✅ yes (once the conformance tool is merged) |
| HT-9 | The same at level `motion`, motor off the mechanism, E-stop in reach | ✅ yes, after HT-8 |

Record each result as in HARDWARE_TESTS.md, with the board's name:
`HW_OK HT-1 nucleo-f446re`, or `HW_FAIL HT-3 nucleo-f446re <what you saw>`.

## How the port works (for the curious)

The code is in
[`firmware/lib/RoboSimDevice/src/boards/stm32/`](../../firmware/lib/RoboSimDevice/src/boards/stm32/).

| Part | Class | How |
|---|---|---|
| Board | `Stm32Board` | 64-bit clock (the core's `micros()`, extended), the 96-bit factory unique id as `uid`, the E-stop input, and a **1 kHz TIM7 interrupt** that runs the control loop |
| Motor | `StepDirMotor` | TIM2 in PWM mode makes the step pulses in hardware; a new speed applies to the step being timed, so it starts within 1 ms. Starts disabled |
| Encoder | `TimerEncoder` | TIM3 in encoder mode counts every edge of A and B (x4); the 16-bit count is extended to 64 bits once per tick |
| Settings | `ClosedLoopStepperSettings` | Applies `CONFIGURE_JOINT`'s `steps_per_rev`, `microsteps` and `cpr` |
| Link | `StreamTransport` | The protocol over `Serial` |

**Two contexts on one core.** There is no RTOS: `loop()` runs `poll()` (the
protocol, the watchdog, telemetry), and the TIM7 interrupt runs
`controlTick()` every millisecond. They share the channels through the board
lock. On this board, taking the lock from `loop()` *masks the TIM7
interrupt*; a tick that falls due meanwhile runs the moment the lock is
released. Inside the interrupt the lock does nothing: nothing else can run
then.

That is a documented difference from
[HARDWARE_ABSTRACTION.md §6](../HARDWARE_ABSTRACTION.md#6-firmware-library--phase-3),
which says the lock is never taken from an interrupt: here the control tick
*is* an interrupt, and the lock knows it (it checks the CPU's interrupt
status register).

**Time budget.** One control tick has 1 ms, 180,000 CPU cycles. One
channel's tick (read the encoder, trajectory, PID, set the step rate) is
estimated at a few thousand cycles, under 20 µs: about 2 % of the budget.
The firmware measures it: `Stm32Board::controlStats()` keeps the longest
tick (`max_us`) and the ticks that overran.

## If something goes wrong

| What you see | Likely cause |
|---|---|
| The app finds no answer to `HELLO` | Wrong port, a serial monitor still open, or the board not flashed. Press the black RESET button and connect again |
| The board always says `ESTOP` | Nothing on PA10, or the E-stop's NC contact is open. That's the fail-safe working |
| The motor hums but doesn't turn | Current limit too low, or `max_step_rate` too high for the motor |
| The joint moves the wrong way | Set `kDirInvert` (motor) or `kEncoderInvert` (encoder) in `board_config.h`, or `direction` in the profile |
| `ENCODER` fault as soon as the motor moves | Encoder noise or wiring: check A/B, ground, and the pull-ups |
| `FOLLOWING_ERROR` on the first move | The encoder counts the other way from the motor: flip `kEncoderInvert` |
