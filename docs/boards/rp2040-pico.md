# Raspberry Pi Pico (RP2040 port)

> Status: 🟡 **builds, not flashed yet.** The firmware compiles for this board
> (`rp2040_pico`, checked by CI). Nobody has run it on a real board: the bench
> tests below are the owner's ([HARDWARE_TESTS.md](../HARDWARE_TESTS.md)).
> The wiring is an **example**, not the owner's PCB.

This page is for you if you have a Raspberry Pi Pico, a step/dir stepper
driver and a stepper motor with an encoder, and you want them to show up in
the simulator as one real joint.

## What the board is

The **Raspberry Pi Pico** is a small, cheap board built around the **RP2040**
microcontroller: **two** Arm Cortex-M0+ cores at 133 MHz, 264 KB of RAM and
2 MB of flash. Its GPIO pins are named **GP0–GP29**; the numbers in this page
are those GPIO numbers, not the header's physical pin numbers.

The Pico has no separate USB-serial chip. The RP2040 itself is the USB device
(*USB CDC*): the board shows up as `/dev/ttyACM0` on Linux, `COMn` on
Windows, with USB id `2E8A:000A`. The baud rate you pick doesn't matter on a
USB CDC port.

Why this board: it's everywhere, and its **PIO** blocks (small programmable
I/O processors) do the hard real-time work in hardware. One PIO state machine
makes the step pulses, another counts the encoder, and the CPU only runs the
control loop once a millisecond, on its own core.

## What you need

| Part | Example | Notes |
|---|---|---|
| Board | Raspberry Pi Pico (or Pico H) | The Pico W works too, but this port doesn't use its Wi-Fi |
| Stepper driver | TMC2209 (in step/dir mode) or A4988 | Logic supply at **3.3 V** |
| Motor | A 1.8° NEMA 17 (200 steps/rev) | Driver current limit set **low** for the first tests |
| Encoder | An incremental A/B (quadrature) encoder, 1000 lines | Open-collector outputs, or 3.3 V push-pull. **Never 5 V on a Pico pin** |
| E-stop | A latching mushroom switch with **two** contacts | One cuts motor power, one (normally closed) goes to the board |
| Resistor | 4.7 kΩ | Holds the driver's EN pin **off** while the board boots |
| Resistors (encoder) | 2 × 2.2–4.7 kΩ | Pull-ups for open-collector encoder outputs |

The firmware's settings for these parts are in
[`firmware/src/rp2040_pico/board_config.h`](../../firmware/src/rp2040_pico/board_config.h).
Values that come from a part's datasheet are marked `EXAMPLE PART`: check
them against yours (maximum step rate, microsteps, encoder lines).

## Wiring

> **EXAMPLE WIRING.** These pins are a suggestion. Every one is marked
> `EXAMPLE WIRING` in `board_config.h`. PIO can use almost any GPIO, so you
> can move them, with one rule: **encoder B must be the GPIO right after
> encoder A** (B = A + 1), because the PIO program reads both at once.

| Signal | GPIO | Header pin | Goes to | Notes |
|---|---|---|---|---|
| STEP | **GP2** | 4 | driver `STEP` | Pulses from a PIO state machine |
| DIR | **GP3** | 5 | driver `DIR` | Set by the same state machine, only while STEP is low |
| EN | **GP4** | 6 | driver `EN` (and a 4.7 kΩ pull-up to 3V3) | Plain output, active low |
| Encoder A | **GP6** | 9 | encoder `A` | PIO input |
| Encoder B | **GP7** | 10 | encoder `B` | Must be A + 1 |
| E-stop | **GP15** | 20 | E-stop **normally closed** contact, other side to GND | Plain input with pull-up |
| Logic supply | 3V3(OUT) | 36 | driver logic supply (`VIO` on a TMC2209, `VDD` on an A4988) | Logic levels match the RP2040's 3.3 V |
| Ground | GND | 3, 8, 13, 18, … | driver logic GND, encoder GND, E-stop | One common ground |
| Encoder power | 3V3(OUT) (or VBUS 5 V) | 36 (or 40) | encoder `VCC` | Per the encoder's datasheet; with 5 V, the outputs must be open-collector |
| Host link | USB | micro-USB | the PC | The Pico's own USB port |
| Bus voltage (optional) | GP26 (ADC0) | 31 | a divider from the motor supply | Not used in the example (`kVbusPin = -1`) |

```mermaid
flowchart LR
    PC["PC: Robotic_Simulator"] -- "USB (CDC serial)" --> PICO["Raspberry Pi Pico"]
    PICO -- "GP2 STEP · GP3 DIR · GP4 EN" --> DRV["Stepper driver<br/>(TMC2209 / A4988)"]
    DRV --> MOT["Stepper motor"]
    MOT --- ENC["A/B encoder<br/>on the shaft"]
    ENC -- "GP6 A · GP7 B" --> PICO
    ESTOP["E-stop<br/>NC contact"] -- "GP15 to GND" --> PICO
    ESTOP -. "second contact cuts" .-> PSU["Motor power supply"]
    PSU --> DRV
```

A few rules that keep you safe:

- **The EN pull-up resistor.** From power-on until the firmware's `setup()`
  runs, the RP2040's pins are inputs with a weak **pull-down**. For an
  active-low EN that would switch the driver **on**. Only the 4.7 kΩ resistor
  from EN to 3V3 keeps the driver unpowered then
  ([SAFETY.md](../SAFETY.md) rule 1). The firmware then drives EN off itself
  before anything else.
- **3.3 V only.** The RP2040's pins are not 5 V tolerant. Use an encoder with
  open-collector outputs and pull-ups to **3V3** (the firmware turns on the
  internal ~50 kΩ pull-ups; 2.2–4.7 kΩ external ones are better), or one that
  runs at 3.3 V.
- **Short encoder wires.** The PIO decoder has no glitch filter. Keep the
  encoder cable short and shielded, or add small RC filters on long runs.
- **Motor supply.** The driver's motor supply (12–24 V) never touches the
  Pico. Only the logic supply and the signals do.

### The E-stop

The E-stop is **fail-safe**, exactly like the ESP32 and STM32 ports':

- Wire a **normally closed (NC)** contact of the E-stop between **GP15** and
  **GND**. The firmware turns on the pin's pull-up.
- Running: the contact is closed, the pin reads LOW.
- Pressed, **or a wire broken or unplugged**: the pin reads HIGH, and the
  board reports `ESTOP` and refuses to enable. A broken wire must stop the
  robot, never hide a pressed button.
- With nothing wired to GP15, the board always reports `ESTOP`. That's on
  purpose.
- The switch's **second contact must cut the motor supply** in hardware
  ([SAFETY.md §1](../SAFETY.md#1-layers-of-protection)). The firmware's
  `ESTOP` is the report, not the brake.
- Don't use the Pico's **BOOTSEL** button as an E-stop: it is normally open,
  and it is how the board enters its bootloader.

## Build

Building only compiles; nothing is sent to a board. Agents and CI do this:

```bash
pio run -e rp2040_pico -d firmware
```

It ends with the memory used, about **17.7 % of the RAM** (46,356 of 262,144
bytes; most of it is the device's 64-message receive queue) and **3.8 % of the
flash** (80,204 of 2,093,056 bytes). The first build downloads the
[community RP2040 platform](https://github.com/maxgerhardt/platform-raspberrypi)
(pinned to one commit in `platformio.ini`, so every build is the same) and
the arduino-pico core, which takes a few minutes. The build also runs
`pioasm` on the two `.pio` programs; the generated `*.pio.h` files are not
committed.

## Flash (the owner only)

> **Agents never flash a board.** Flashing is the owner's bench step, with the
> **motor supply off** ([HARDWARE_TESTS.md](../HARDWARE_TESTS.md#-the-one-rule)).

With the motor supply off, either:

- **Over USB from PlatformIO.** Plug the Pico in and run

  ```bash
  pio run -e rp2040_pico -d firmware -t upload
  ```

  PlatformIO opens the port at 1200 baud, which reboots the Pico into its
  bootloader, and copies the firmware.
- **By hand (BOOTSEL).** Hold the white **BOOTSEL** button while you plug the
  Pico in. It shows up as a USB drive called `RPI-RP2`. Copy
  `firmware/.pio/build/rp2040_pico/firmware.uf2` onto it; the Pico flashes
  itself and restarts. This always works, even when the running firmware
  doesn't answer.

**Opening the port doesn't reset a Pico** (unlike many ESP32 boards). The
board starts when it gets power, and keeps running while the app connects and
disconnects. So:

- After a power-up, wait about a second for the USB port to appear.
- The device keeps its state between connections. A latched fault is still
  there when you reconnect; clear it from the app. An enabled channel is
  stopped by the watchdog as soon as the app's heartbeats stop
  ([SAFETY.md](../SAFETY.md) rule 3).
- The board only talks when the app speaks first. Close any serial monitor
  before you connect the app, or the port is busy.

### A hardware profile for the app

The app needs a hardware profile that says which port and which motor this
is. Until one ships for this board, copy
[`profiles/placeholder_esp32.yaml`](../../profiles/placeholder_esp32.yaml) and
change two things:

- `match_vid_pid: "2E8A:000A"`: the Pico running arduino-pico (or set
  `port:` to your port, e.g. `/dev/ttyACM0`);
- `steps_per_rev`, `microsteps` and `cpr`: the same values as in
  `board_config.h`.

## Bench tests that apply

Run them in order, with the setup from
[HARDWARE_TESTS.md "Before you start"](../HARDWARE_TESTS.md#-before-you-start)
(current limit low, motor off the mechanism, E-stop in reach). Where a test
says `esp32_placeholder`, use `rp2040_pico`.

| ID | Test | Applies? |
|---|---|---|
| HT-1 | Connect, `HELLO_ACK` (`device: robosim-rp2040`, `board: rpi-pico`, a 16-digit `uid`) and `CAPABILITIES` | ✅ yes |
| HT-2 | Jog ±5°: direction and scale | ✅ yes |
| HT-3 | Pull USB while moving: motion stops within `watchdog_ms`, `WATCHDOG` latched | ✅ yes, with one twist: the Pico is powered by that USB cable, so pulling it turns the whole board off (its pins go back to inputs, and the EN pull-up switches the driver off). To test the watchdog itself, power the Pico from an external 5 V on **VSYS** (pin 39) through a Schottky diode, so only the link is cut |
| HT-4 | Block the motor at low current: `FOLLOWING_ERROR` | ✅ yes |
| HT-5 | Press the physical E-stop: power cut, `ESTOP` reported | ✅ yes (GP15 wiring above) |
| HT-6 | The 3D robot follows the real encoder | ✅ yes |
| HT-7 | Over Wi-Fi | ❌ no: this port uses USB only (a Pico W's Wi-Fi isn't used) |
| HT-8 | `robotic-simulator conformance --serial PORT` at level `protocol` passes | ✅ yes (once the conformance tool is merged) |
| HT-9 | The same at level `motion`, motor off the mechanism, E-stop in reach | ✅ yes, after HT-8 |

Record each result as in HARDWARE_TESTS.md, with the board's name:
`HW_OK HT-1 rpi-pico`, or `HW_FAIL HT-3 rpi-pico <what you saw>`.

## How the port works (for the curious)

The code is in
[`firmware/lib/RoboSimDevice/src/boards/rp2040/`](../../firmware/lib/RoboSimDevice/src/boards/rp2040/).

| Part | Class | How |
|---|---|---|
| Board | `Rp2040Board` | The 64-bit microsecond timer, the flash chip's 64-bit unique id as `uid`, the E-stop input, a pico-sdk mutex for the lock, and the **1 kHz control loop on core 1** |
| Motor | `PioStepMotor` | A PIO state machine (`step_generator.pio`) makes every STEP edge and sets DIR; the CPU only writes a new rate when it changes. Starts disabled |
| Encoder | `PioQuadratureEncoder` | A PIO state machine (`quadrature_encoder.pio`, from pico-examples) counts every edge of A and B (x4); the 32-bit count is extended to 64 bits once per tick |
| Settings | `ClosedLoopStepperSettings` | Applies `CONFIGURE_JOINT`'s `steps_per_rev`, `microsteps` and `cpr` |
| Link | `StreamTransport` | The protocol over the USB `Serial` |

**Two cores.** Core 0 runs `loop()`: `poll()` (the protocol, the watchdog,
telemetry) and the USB stack. Core 1 runs `loop1()`, which never returns: it
calls `controlTick()` every 1000 µs on a fixed grid, spinning between ticks.
The two share the channels through the board lock, a pico-sdk mutex. A tick
that has to wait for the lock (while `poll()` holds it around one channel
access) starts on time and runs a little longer; it doesn't shift the next
tick.

**PIO budget.** One channel uses 2 of the 8 state machines and 49 of the 64
instruction words: the step program on one PIO block, the encoder program on
the other. More channels share the two programs, up to 4 channels.

**Time budget.** One control tick has 1 ms, 133,000 CPU cycles, on a core
that does nothing else. One channel's tick (read the encoder, trajectory, PID,
set the step rate) is estimated at well under 100 µs on the M0+, which has no
floating-point unit. The firmware measures it: `Rp2040Board::controlStats()`
keeps the longest tick (`max_us`), the latest start after its deadline
(`max_late_us`) and the ticks that overran.

**Don't write flash while a channel is enabled.** arduino-pico pauses core 1
during a flash write (EEPROM, LittleFS), and with it the control loop. The
firmware never does; keep it that way if you add features.

## If something goes wrong

| What you see | Likely cause |
|---|---|
| No serial port appears | A charge-only USB cable, or the Pico is in BOOTSEL mode (it shows the `RPI-RP2` drive instead): flash it |
| The app finds no answer to `HELLO` | Wrong port, a serial monitor still open, or the board not flashed. Unplug and plug the Pico in again, then connect |
| The board always says `ESTOP` | Nothing on GP15, or the E-stop's NC contact is open. That's the fail-safe working |
| The motor turns as soon as the Pico gets power | The EN pull-up is missing: add the 4.7 kΩ from EN to 3V3 |
| The motor hums but doesn't turn | Current limit too low, or `max_step_rate` too high for the motor |
| The joint moves the wrong way | Set `kDirInvert` (motor) or `kEncoderInvert` (encoder) in `board_config.h`, or `direction` in the profile |
| `ENCODER` fault as soon as the motor moves | Encoder noise or wiring: check A/B (B on the GPIO after A), ground, and the pull-ups |
| `FOLLOWING_ERROR` on the first move | The encoder counts the other way from the motor: flip `kEncoderInvert` |
