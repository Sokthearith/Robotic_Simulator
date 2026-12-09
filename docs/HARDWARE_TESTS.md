# 🧪 Hardware bench tests (owner only)

> Status: 📋 **not run yet.** The firmware builds in CI for the ESP32 (a
> **placeholder** board config, USB and Wi-Fi), an STM32 Nucleo-F446RE, a
> Raspberry Pi Pico and an Arduino Mega 2560 (Phase 4, example wiring).
> Nobody has flashed any of them. Phases 3 to 6 stay 🟡 "done in
> simulation, hardware test pending" until these tests pass.

## 🧰 Your bench (owner, 2026-12-08)

Your real hardware is **laptop USB-C → FireBeetle 2 ESP32-E → CAN (an MCP2515
SPI module, or a TJA1050/MCP2562 transceiver on the ESP32's TWAI pins) → MKS
ODrive Mini** (ODrive firmware 0.5.x, CANSimple, node ID 2, 1:100 gearbox).
The page [boards/esp32-can-odrive.md](boards/esp32-can-odrive.md) has the
wiring. This replaces the "custom closed-loop stepper PCB" the Phase 3 docs
guessed at.

The RoboSimDevice ODrive driver comes in **Phase 5** (P5-T10, P5-T11,
[ADR-0014](adr/0014-odrive-can-channel.md)). Until then:

- **HT-1 to HT-6** below are written for a step/dir stepper on the
  `esp32_placeholder` build. On your bench they wait for the ODrive driver;
  HT-10 to HT-15 (end of this page) are their ODrive versions.
- **HT-7 to HT-9** apply to any board that runs the firmware today.

These six tests check, on a real board and a real motor, what the automated
tests can only check in simulation: that the motor goes the right way and the
right distance, and that every safety layer of [SAFETY.md](SAFETY.md) really
stops it. They follow the bench procedure of
[SAFETY.md §3](SAFETY.md#3-bench-test-procedure-for-new-hardware-phase-3), one
test per step.

---

## 🚫 The one rule

> **Only the project owner runs these tests, by hand, at the bench.**
>
> AI agents and CI **never** flash a board, open a serial port to real
> hardware, or send a command that could move a motor. They write and build
> the firmware, and wait for your `HW_OK` / `HW_FAIL` lines.

---

## 🧰 Before you start

Tick every box before you power a motor.

### 1. Put the real PCB facts in the firmware

The firmware's board file is
[`firmware/src/esp32_placeholder/board_config.h`](../firmware/src/esp32_placeholder/board_config.h).
Every value an agent had to invent is marked `PLACEHOLDER (NEEDS_HUMAN)`.
List them all with:

```bash
grep -rn "PLACEHOLDER (NEEDS_HUMAN)" firmware/ profiles/
```

Replace **each one** with the real value, then delete its marker. The list
in `board_config.h`:

| What | Name | Placeholder | Where to find the real value |
|---|---|---|---|
| MCU module | (comment) | ESP32-WROOM-32, `board = esp32dev` | The PCB's schematic. Another module may need another `board =` in `platformio.ini` |
| Host link | (comment) | UART0 through a CP2102 (`10C4:EA60`) | The PCB's USB-serial chip; also `match_vid_pid` in the profile |
| Stepper driver | (comment) | a generic step/dir driver (A4988, DRV8825, TMC2209) | The PCB's driver chip |
| STEP pin | `kStepPin` | GPIO 26 | Schematic |
| DIR pin | `kDirPin` | GPIO 27 | Schematic |
| EN pin | `kEnPin` | GPIO 25 | Schematic (`-1` if the driver has none) |
| EN polarity | `kEnActiveHigh` | `false` (low = on) | Driver datasheet |
| Direction | `kDirInvert` | `false` | Found in HT-2 |
| Max step rate | `kMaxStepRate` | 20,000 steps/s | Driver datasheet and what the motor can do |
| DIR setup time | `kDirSetupUs` | 5 µs | Driver datasheet |
| Full steps per rev | `kStepsPerRev` | 200 (1.8°) | Motor datasheet |
| Microsteps | `kMicrosteps` | 16 | The driver's MS pins or jumpers on the PCB |
| Encoder | (comment) | a 1000-line A/B encoder on the motor shaft | Encoder datasheet |
| Encoder A pin | `kEncoderPinA` | GPIO 32 | Schematic |
| Encoder B pin | `kEncoderPinB` | GPIO 33 | Schematic |
| Counts per rev | `kEncoderCpr` | 4000 (1000 lines × 4) | Encoder lines × 4 |
| Encoder direction | `kEncoderInvert` | `false` | Found in HT-1 and HT-2 |
| Encoder pull-ups | `kEncoderPullups` | `true` | Encoder output type (open collector needs them) |
| Glitch filter | `kEncoderGlitchNs` | 1000 ns | Shorter than the shortest real pulse at top speed |
| Plausible speed | `kEncoderMaxRevPerS` | 50 rev/s | Comfortably above the motor's top speed |
| Following-error limit | `kFollowingErrorRad` | 0.5 rad at the motor | How far the motor may lag before it counts as blocked |
| E-stop pin | `kEstopPin` | GPIO 13 | Schematic (`-1` if not wired to the MCU) |
| E-stop level | `kEstopActiveHigh` | `true` | See "E-stop wiring" below |
| E-stop pull-up | `kEstopPullup` | `true` (internal) | Schematic (an external 4.7 kΩ is better) |
| E-stop release time | `kEstopReleaseMs` | 50 ms | Longer if the switch bounces |
| Bus-voltage pin | `kVbusPin` | `-1` (not measured) | Schematic: an ADC1 pin (GPIO 32–39) with a divider |
| Bus-voltage divider | `kVbusScale` | 11 | (R_top + R_bottom) / R_bottom |

Also fill in the matching values in the hardware profile
[`profiles/placeholder_esp32.yaml`](../profiles/placeholder_esp32.yaml)
(`steps_per_rev`, `microsteps`, `cpr`, the PID gains, `gear_ratio`,
`direction`). The app sends `steps_per_rev`, `microsteps` and `cpr` to the
board when it enables the motors, so they must agree with `board_config.h`.

> 💡 **Gear ratio:** the firmware works at the **motor shaft**. The gear ratio
> between motor and joint lives only in the profile's `mapping`.

### 2. Wire a real E-stop

- A latching mushroom switch that **cuts motor power** (the driver's motor
  supply), not just a signal. This is what actually stops the motor
  ([SAFETY.md §1](SAFETY.md#1-layers-of-protection)).
- A second, **normally closed** contact of the same switch between the E-stop
  pin and GND. Running = the contact is closed, the pin reads LOW. Pressed,
  or a wire broken or unplugged = the pin reads HIGH = E-stop. That is why
  `kEstopActiveHigh` is `true`: a broken wire must stop the robot, never hide
  a pressed button.
- With no E-stop wired to the pin, the board always reports `ESTOP` and
  refuses to enable. That is on purpose.

### 3. Make the motor harmless

- [ ] Driver current limit set **low** (about a third of the motor's rating).
- [ ] Motor **off the mechanism**, on the bench, with a flag on the shaft (a
  piece of tape) so you can see small moves.
- [ ] The board holds the driver's EN pin **off** with a resistor. Between
  reset and the first lines of `setup()` the ESP32's pins float; only that
  resistor keeps the driver unpowered then (SAFETY.md rule 1).
- [ ] Nothing loose near the shaft: no cables, no fingers.

### 4. Software ready

- [ ] The app runs ([GETTING_STARTED.md](GETTING_STARTED.md)), and you can
  connect to the **Simulated device** in the Hardware wizard.
- [ ] PlatformIO is installed (`~/.platformio/penv/bin/pio`, or `pip install platformio`).
- [ ] For HT-2 and later: motion in hardware mode (P3-T8) and wizard step ④
  (P3-T10) are merged.

---

## ⚡ Flash the firmware

With the board on USB, the motor supply **off**:

```bash
pio run -e esp32_placeholder -d firmware -t upload
```

PlatformIO finds the port by itself. If it picks the wrong one, add
`--upload-port /dev/ttyUSB0` (Linux) or `--upload-port COM5` (Windows). On
some dev boards you have to hold the **BOOT** button while the upload starts.

The board then sits silent: it only talks when the app speaks first. Close
any serial monitor before you connect the app, or the port is busy.

---

## 📝 How to record a result

After each test, add one line to the status board,
`/home/den/Documents/RS-status/phase.md`:

```bash
echo "$(date -Iseconds) HW_OK HT-1" >> /home/den/Documents/RS-status/phase.md
```

```bash
echo "$(date -Iseconds) HW_FAIL HT-3 stopped after ~600 ms, not 250" >> /home/den/Documents/RS-status/phase.md
```

`HW_OK HT-n` when everything under "What to look for" held. `HW_FAIL HT-n
<notes>` otherwise, with what you saw: the agents turn each `HW_FAIL` into a
fix task. Stop at the first failure of HT-3, HT-4 or HT-5: those are the
safety layers.

---

## The tests

| ID | Test | Needs |
|---|---|---|
| [HT-1](#ht-1-connect-hello_ack-and-capabilities) | Flash `esp32_placeholder` (with the real pin map), connect, check `HELLO_ACK` and `CAPABILITIES` | the PCB facts |
| [HT-2](#ht-2-jog-5-direction-and-scale) | Jog ±5°: direction and scale match reality | HT-1 |
| [HT-3](#ht-3-pull-the-usb-cable-while-moving) | Pull USB while moving: motion stops within `watchdog_ms`, `WATCHDOG` latched | HT-1 |
| [HT-4](#ht-4-block-the-motor-following_error) | Block the motor at low current: `FOLLOWING_ERROR` | HT-1 |
| [HT-5](#ht-5-press-the-physical-e-stop) | Physical E-stop: power cut, `ESTOP` reported | HT-1 + E-stop wiring |
| [HT-6](#ht-6-the-measured-robot-follows-the-encoder) | The measured robot in the browser follows the real encoder | HT-2 |
| [HT-7](#ht-7-over-wi-fi-the-watchdog-stops-the-motor) | Over Wi-Fi: connect by address, jog ±5°, then switch the router off: motion stops within `watchdog_ms`, `WATCHDOG` latched | `esp32_placeholder_wifi` + HT-1 |
| [HT-8](#ht-8-the-conformance-tool-level-protocol) | `robotic-simulator conformance --serial PORT` at level `protocol` passes | that board flashed |
| [HT-9](#ht-9-the-conformance-tool-level-motion) | The same at level `motion`, motor off the mechanism, E-stop in reach | HT-8 |

**Which tests apply to which board** (each board page has the details):

| Board | Env | HT-1…HT-6 | HT-7 | HT-8, HT-9 | Board page |
|---|---|---|---|---|---|
| ESP32 (placeholder config) | `esp32_placeholder` | ✅ | ❌ USB only | ✅ | this page |
| ESP32 over Wi-Fi | `esp32_placeholder_wifi` | ✅ | ✅ | ✅ (`--tcp`) | this page |
| STM32 Nucleo-F446RE | `stm32_nucleo_f446re` | ✅ | ❌ no Wi-Fi | ✅ | [stm32-nucleo-f446re.md](boards/stm32-nucleo-f446re.md) |
| Raspberry Pi Pico | `rp2040_pico` | ✅ | ❌ USB only | ✅ | [rp2040-pico.md](boards/rp2040-pico.md) |
| Arduino Mega 2560 | `arduino_mega2560` | ✅ (a DC motor) | ❌ no Wi-Fi | ✅ | [arduino-mega2560.md](boards/arduino-mega2560.md) |
| Your ESP32 + CAN + ODrive | `esp32_odrive` (Phase 5) | → HT-10…HT-15 | — | → HT-10, HT-11 | [esp32-can-odrive.md](boards/esp32-can-odrive.md) |

Record a result with the board's name: `HW_OK HT-8 rpi-pico`,
`HW_FAIL HT-3 nucleo-f446re <notes>`.

### HT-1: Connect, `HELLO_ACK` and `CAPABILITIES`

*SAFETY.md §3 steps 1 and 2.* Motor supply **off** for the whole test.

1. Flash the firmware (above). Keep the motor supply off.
2. Start the app, click **Hardware**, choose the board's serial port in the
   **Connect hardware** wizard and press **Connect**.
3. On the identify step, read what the board says about itself.
4. Without enabling anything, turn the motor shaft slowly **by hand**, one full
   turn forward, then back. Watch the joint in the 3D view (or `pos` in the
   status bar's telemetry).
5. Turn it **ten full turns** one way, by hand, then back to the start mark.
6. Disconnect.

**What to look for**

- The wizard connects at the first try, or after the app's own retry. Many
  ESP32 boards reset when the port opens (DTR/RTS): the firmware answers
  `HELLO` within 50 ms of finishing its boot, but a `HELLO` sent while it is
  still booting is lost. Note any `HW_TIMEOUT` on the first connect
  ([HARDWARE_ABSTRACTION.md §3](HARDWARE_ABSTRACTION.md#device-manager)).
- `HELLO_ACK`: device `robosim-esp32`, board `placeholder-esp32` (rename it
  once it's the real PCB), firmware `0.1.0`, protocol `0`, a `uid` of 12 hex
  digits (the chip's MAC address: the same on every connect), `1` channel.
- `CAPABILITIES`: channel 0 with motor `stepper_closed_loop`, encoder
  `quadrature`, control `position` and `velocity`, telemetry `pos`, `vel`,
  `err`, `out`, `max_rate_hz` 1000; `watchdog_ms` 250.
- The board reports state `idle` and no fault (with the E-stop released).
- Step 4: one turn by hand changes the motor position by 2π rad (6.28 rad,
  360° at the motor; divide by the gear ratio for the joint), within a few
  counts. If it reads 3.14 or 12.57, `kEncoderCpr` is wrong.
- Step 5: ten turns and back return to the start within a few counts, with no
  `ENCODER` fault. (Ten turns cross the pulse counter's 16-bit limit, which
  the firmware must carry over without a jump.)
- Optional, from a terminal, the handshake time on a board that has already
  booted (expect well under 50 ms):

  ```bash
  .venv/bin/python - <<'EOF'
  import asyncio, time
  from robotic_simulator.hardware.devices.client import DeviceClient
  from robotic_simulator.hardware.transports.serial import SerialTransport

  async def main(port: str) -> None:
      transport = await SerialTransport.open(port, 921600)
      await asyncio.sleep(1.5)            # the board may reset when the port opens
      client = DeviceClient(transport)
      t0 = time.monotonic()
      info = await client.connect()       # HELLO, then GET_CAPABILITIES
      print(f"handshake: {1000 * (time.monotonic() - t0):.1f} ms")
      print(info.hello)
      print(info.capabilities)
      print(await client.status())
      await client.close()

  asyncio.run(main("/dev/ttyUSB0"))       # your port
  EOF
  ```

**Record** `HW_OK HT-1`, or `HW_FAIL HT-1 <what differed>`.

### HT-2: Jog ±5°: direction and scale

*SAFETY.md §3 step 3.* Motor supply **on**, current limit low, motor off the
mechanism.

1. Connect, map the joint to channel 0 (wizard step ③), go to step ④
   **Test and enable**.
2. Press **+5°** once. Watch the flag on the shaft.
3. Press **−5°** once.
4. Press **+5°** eighteen times (90° at the joint), then **−5°** eighteen times.
5. Press **STOP**.

**What to look for**

- Step 2: the shaft turns a small step **in the direction the 3D joint
  moves**, and the measured change shown is +5° (± 0.2°).
- Step 4: a quarter turn of the joint (90° × the gear ratio at the motor) and
  back to the start mark.
- No fault at any point.

**If it's wrong**

| You see | Cause | Fix |
|---|---|---|
| The motor hums, jumps, and `FOLLOWING_ERROR` or `LIMIT` appears at once | The encoder counts the opposite way to the motor (a runaway, stopped by the device) | Flip `kEncoderInvert` (or `kDirInvert`) in `board_config.h`, re-flash |
| It moves the right amount, the wrong way | Joint vs motor direction | Use **flip direction** in step ④ (the profile's `direction: -1`) |
| It moves 2×, ½× or 16× too far | A scale is wrong | Check `microsteps`, `steps_per_rev`, `cpr` (board and profile agree?) and `gear_ratio` |

**Record** `HW_OK HT-2`, or `HW_FAIL HT-2 <notes>`.

### HT-3: Pull the USB cable while moving

*SAFETY.md §3 step 4: the device watchdog.*

> ⚠️ If the ESP32 is powered **only** from USB, pulling the cable switches the
> whole board off, and the driver is held off only by the EN resistor. That
> tests the resistor, not the watchdog. Power the board from its own supply
> for this test, or use the "kill the backend" variant below.

1. Enable the motor (step ④), set the speed low (25 %, the default after enable).
2. Start a long, slow move: drag the joint slider by 90°.
3. While it moves, **pull the USB cable**. Count, or film the shaft with your
   phone.
4. Plug it back in, reconnect from the app.
5. Try to move: it must be refused. Press **Clear fault**, then **Enable
   motors**, then move a little.

*Variant without unplugging:* in step 3, kill the backend instead
(`kill -9 <pid of robotic-simulator>`): it can't send `STOP` on its way out,
so only the board's watchdog stops the motor.

**What to look for**

- The shaft stops within `watchdog_ms` (250 ms) plus the deceleration time
  (`v² / 2a` with the configured limits, a few tens of ms at 25 % speed).
  It doesn't creep on afterwards.
- On reconnect the app shows the latched fault `WATCHDOG` on channel 0.
- Motion is refused until **Clear fault** and **Enable motors**; then it
  works again.

**Record** `HW_OK HT-3`, or `HW_FAIL HT-3 <how long it took, what it showed>`.

### HT-4: Block the motor: `FOLLOWING_ERROR`

*SAFETY.md §3 step 5.* Only with the current limit **low** and a small motor
off the mechanism. Hold the shaft with a cloth or glove. Never block a geared
mechanism by hand.

1. Enable, speed 25 %.
2. Grip the shaft firmly.
3. Command a 90° move with the joint slider. Keep holding.
4. Let go. Try to move again.

**What to look for**

- Within a moment of starting the move, the motor gives up: the app shows
  `FOLLOWING_ERROR` on channel 0, and the shaft turns freely (the driver is
  disabled, not just stopped). The threshold is `kFollowingErrorRad` (0.5 rad,
  about 29° at the motor).
- After you let go nothing moves by itself. Motion needs **Clear fault** and
  **Enable motors**.

**Record** `HW_OK HT-4`, or `HW_FAIL HT-4 <notes>`.

### HT-5: Press the physical E-stop

*SAFETY.md §3 step 6.*

1. Enable, speed 25 %, start a slow 90° move.
2. **Press the E-stop** while it moves.
3. Try **Enable motors** with the E-stop still pressed.
4. Release the E-stop. Try to move without clearing.
5. **Clear fault**, **Enable motors**, move a little.
6. With the motor disabled, unplug the E-stop's signal wire from the board.
   Then plug it back in, **Clear fault**.

**What to look for**

- Step 2: motor power is cut at once (the shaft turns freely by hand, the
  driver's power LED, if any, goes out), and the app shows `ESTOP`. The
  board's state is `estop`.
- Step 3: refused.
- Step 4: still refused: the fault stays latched after the release.
- Step 5: works again.
- Step 6: unplugging the wire reports `ESTOP` too (a broken wire must never
  look like "released").

**Record** `HW_OK HT-5`, or `HW_FAIL HT-5 <notes>`.

### HT-6: The measured robot follows the encoder

*The 3D view shows what the board measures, not what it was told.*

1. Connect in hardware mode, motors **disabled**.
2. Turn the shaft by hand, slowly, a quarter turn of the joint, and back.
3. Enable, and move the joint with the slider and with IK, at 25 % speed.

**What to look for**

- Step 2: the 3D robot's joint follows your hand smoothly (telemetry at 50 Hz),
  the same way and the same angle (90° at the joint for a quarter turn of the
  joint).
- Step 3: the measured robot follows the translucent **ghost** (the commanded
  pose) closely and settles on it. The status bar shows the link `ok`.

**Record** `HW_OK HT-6`, or `HW_FAIL HT-6 <notes>`.

### HT-7: Over Wi-Fi, the watchdog stops the motor

*A dropped network link stops the motor, exactly like a pulled USB cable.*

1. Copy `firmware/src/esp32_placeholder/wifi_secrets.example.h` to
   `wifi_secrets.h` (git-ignored) and fill in your network. Flash
   `pio run -e esp32_placeholder_wifi -d firmware -t upload`. The serial
   monitor prints the board's address.
2. In the app, connect over the network (*Network (Wi-Fi)* in the connect
   wizard, P4-T9: the address, port 5757). Map, enable, and jog ±5°.
3. Start a slow move, and switch the Wi-Fi router off (or walk the laptop out
   of range).

**What to look for**

- Step 3: the motor stops within `watchdog_ms` (250 ms in the example builds) of the last
  message. After reconnecting, the device reports `WATCHDOG` latched and
  nothing moves until you clear it and enable again.
- A second computer that connects while you are connected gets
  "another computer is connected to this device" (`# busy`).

**Record** `HW_OK HT-7`, or `HW_FAIL HT-7 <notes>`.

### HT-8: The conformance tool, level `protocol`

*The board speaks protocol v0 exactly like FakeDevice. This level sends no
motion at all.*

```bash
robotic-simulator conformance --serial /dev/ttyACM0 --json ht8-report.json   # USB
robotic-simulator conformance --tcp 192.168.1.42 --json ht8-report.json      # Wi-Fi
```

**What to look for:** exit code 0, every check `pass` or `skip` (a `skip`
needs a test hook only the PC builds have). Keep the JSON report.
[CONFORMANCE.md](CONFORMANCE.md) explains each check.

**Record** `HW_OK HT-8 <board>`, or `HW_FAIL HT-8 <board> <failed check ids>`.

### HT-9: The conformance tool, level `motion`

*The same, with moves, STOP and limits. The motor turns.*

1. Motor **off the mechanism** (or the joint free to turn), motor current
   low, E-stop in reach.
2. Run the motion level. `--allow-motion` is your word that the SAFETY.md §3
   bench checklist is done; the tool prints that checklist first, then starts:

```bash
robotic-simulator conformance --serial /dev/ttyACM0 --level motion --allow-motion --json ht9-report.json
```

**What to look for:** exit code 0. The checks set fast test limits (±3 rad,
8 rad/s), so the motor turns up to about three turns either way; STOP stops it
at once. Ctrl-C stops the run at any time.

**Record** `HW_OK HT-9 <board>`, or `HW_FAIL HT-9 <board> <failed check ids>`.

---

## 🔌 Your bench: ESP32 + CAN + ODrive (Phase 5, after P5-T11)

They can only run once the ODrive driver (P5-T11) is merged and the
`esp32_odrive` env exists. Wiring: [boards/esp32-can-odrive.md](boards/esp32-can-odrive.md).

| ID | Test | Needs |
|---|---|---|
| HT-10 | `esp32_odrive` flashed; the ODrive's own current, velocity and trajectory limits set with odrivetool no looser than the robot file; `robotic-simulator conformance --serial PORT` at level `protocol` passes; the ODrive's heartbeat seen. **Check steps:** (1) in odrivetool, `odrv0.axis0.config.enable_watchdog` is `True` and `watchdog_timeout` is `0.2`; (2) `odrv0.axis0.config.startup_closed_loop_control` is `False`; (3) power-cycle the ODrive alone (the ESP32 stays up): the axis comes up in IDLE and the app shows `DRIVER` and the joint not homed; (4) before flashing, set `kCurrentLimitA` in `board_config.h` to the low bench current (the same as or lower than odrivetool's `current_lim`); with it at `0`, ENABLE is refused naming `kCurrentLimitA`; (5) after an ENABLE, read `odrv0.axis0.motor.config.current_lim` in odrivetool: it equals `kCurrentLimitA`; (6) with the ODrive's supply off for more than a second, ENABLE is refused with `DRIVER` ("isn't answering"), and after powering it up the axis stays in IDLE. (With the ODrive silent the board answers HELLO up to 250 ms later than usual after a reset: it waits for the first heartbeat.) | the bench, MCP2515 back end |
| HT-11 | The same at level `motion`, motor **off the gearbox output** or the joint free to turn, E-stop in reach. **Check steps:** (1) STOP `disable` while the motor turns puts the axis in IDLE within one tick (two with a second ODrive on the bus): the motor coasts at once; (2) stop the host's heartbeats (close the app): the firmware watchdog does the joint's `stop_mode` (`disable`: IDLE within `watchdog_ms`; `decel`: ramps down and holds); (3) **pull the USB cable while the motor turns**: the FireBeetle is USB-powered, so the ESP32 stops and this tests the **ODrive's own watchdog**: the axis goes IDLE within about 0.2 s (`odrv0.axis0.error` shows the watchdog). With the ODrive's default gains (`pos_gain` 20) a decelerated stop may miss the conformance suite's settling windows (the simulation uses 40); if so, record the check ids and raise `pos_gain` (HT-13) rather than loosening the checks | HT-10 |
| HT-12 | The TWAI back end (`esp32_odrive`) with a TJA1050/MCP2562 transceiver: **HT-10 steps 1–6**, including step 6 (ENABLE with the ODrive unpowered is refused, and after power-up the axis stays IDLE), **plus** STOP `disable` while the motor turns → IDLE within one tick. These cover the TWAI abort path (`twai_stop` + `twai_start`), which no simulation runs | the transceiver |
| HT-13 | In the app: enable, jog ±5°, step test with the default ODrive gains, then a `pos_gain` change while enabled; record and download the CSV | HT-11 |
| HT-14 | System identification on the HT-13 recording: compare the fitted τ with the ODrive's configured bandwidth; note the numbers | HT-13 |
| HT-15 | The `01_ODriveCAN` example from the Arduino IDE (library installed from `firmware/lib/RoboSimDevice`): HT-10 passes with it | HT-10 |

## 🛠️ Your bench: hardware setup, `dclab_arm` and `bin1` (Phase 6)

They use the same bench as HT-10…HT-15. The sketch comes from the robot
editor's Hardware tab ([HARDWARE_SETUP.md](HARDWARE_SETUP.md)).

| ID | Test | Needs |
|---|---|---|
| HT-20 | The hardware setup's sketch for the owner's bench, flashed: HT-10 (Phase 5) passes with it. **Before flashing:** set each ODrive's current limit in the sketch (the `FILL IN` constant, e.g. `SHOULDER_CURRENT_LIMIT_A`, to the low bench current); left at `0`, the board doesn't start and says why | P5 HT-10 |
| HT-21 | `dclab_arm` with the saved profile: enable, jog each joint ±5°, the model follows the encoders. **Before a motor turns:** check each joint's `direction` and `zero_offset` against the real arm (the robot file ships `direction: 1`, `zero_offset: 0`) | HT-20 |
| HT-22 | The owner's ESP32 + ODrive bench over USB at 921,600 baud in `bin1`: 500 Hz × 2 channels × `pos`, `vel`, `err` for 60 s with no dropped frames; unplug the USB cable mid-stream, the motors stop within `watchdog_ms`, reconnect starts in v0 | P5 HT-10 |

## 🧩 Phase 7: new drivers and encoders

These use the driver catalog and sketch generator of Phase 7
([HARDWARE_SETUP.md](HARDWARE_SETUP.md)). Same rules as above: motor off
the mechanism, low current, E-stop in reach.

| ID | Test | Needs |
|---|---|---|
| HT-30 | A dual-PWM DC driver (`in_in`): a TB6612FNG and a BTS7960 (with a level shifter) on an ESP32, from the generated sketch; enable, jog ±5°, a step test, ten direction changes with no driver fault. The hardware setup refuses the BTS7960 without the level shifter | a generated sketch |
| HT-31 | An AS5047 (SPI) and an AS5600 (I2C) on an ESP32: the direction is right, note the noise at rest | a generated sketch |
| HT-32 | A joint encoder (`encoder2`, an AS5600 after a belt) beside the motor encoder: both stream (`pos2`), and the lab's encoder compare on a ±4° triangle pattern shows the belt's backlash (a few tenths of a degree) and a gear check within 1 % of what you count by hand | HT-31 |
| HT-33 | The calibration wizard's wiring and direction steps on a motor you wired wrong on purpose (swap a motor coil pair, then an encoder's A/B): each mistake is found and named in plain words; after *Save* (or regenerating the sketch for a reversed open-loop stepper) the direction step passes. No move is larger than 15° | HT-2 |
| HT-34 | The gear step (±15° at 25 % speed, with `encoder2`) and the protractor step (without): the ratio measured agrees with the one you count to 1 %; after *Save* the profile has it and a `calibrated` block | HT-32 |
| HT-35 | Bench confirmation: before *On the bench, E-stop in reach* every calibration move, autotune and test pattern is refused and nothing moves; pressing STOP, pulling the USB cable or a fault clears it, and the next move is refused again | HT-3 |
| HT-36 | An RC servo (SG90 or MG996R) on a PWM pin: *Enable motors* first lists the servo and its park angle; enable only after confirming, and the servo jumps to that angle (no further); a joint with an encoder and no motor streams its position when turned by hand and never moves | a generated sketch |
| HT-37 | Automatic tuning on a closed-loop motor: ≤ 6 steps of 5°, it stops when the overshoot passes the limit you set, asks before a gain above 10× the start, and *Keep* then *Save* writes the gains to the profile (the board's flash is untouched: power-cycle it and the old gains are back until the next enable) | HT-2 |
| HT-38 | The motor lab: a sine, a triangle and a back-and-forth pattern of 10° play, are recorded and stop at once with STOP; amplitudes over 15° or periods too short for 25 % speed are refused. *Auto* telemetry picks a rate the link carries with no dropped frames | HT-35 |
| HT-39 | A generated sketch per driver you own, flashed on your ESP32 boards: `robotic-simulator conformance --serial PORT` at level `protocol` passes | HT-30 |

HT-32…HT-38 drive the motor lab and calibration (✅ in the backend against
FakeDevice; the screens come with the new UI). They follow
[SAFETY.md](SAFETY.md) rules 11 and 12: every calibration move and pattern
needs the bench confirmation, stays within 15° and 25 % speed, and saves to
the profile, never to the board.

---

## ✅ After all six pass

Only then (SAFETY.md §3 step 7):

1. Set the motor current to its working value.
2. Attach the mechanism. Check the robot file's joint limits against the real
   end stops, with margin.
3. Repeat HT-2 and HT-4 with the mechanism on, at 25 % speed.
4. Rename `placeholder-esp32` and the environment once nothing is a
   placeholder any more.
