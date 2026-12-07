# 🧪 Hardware bench tests (owner only)

> Status: 📋 **not run yet.** The ESP32 firmware builds (P3-T5) for a
> **placeholder** board: the pins and parts are invented until the real PCB's
> facts are known. Nobody has flashed it. Phase 3 stays 🟡 "done in
> simulation, hardware test pending" until HT-1 to HT-6 pass.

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

---

## ✅ After all six pass

Only then (SAFETY.md §3 step 7):

1. Set the motor current to its working value.
2. Attach the mechanism. Check the robot file's joint limits against the real
   end stops, with margin.
3. Repeat HT-2 and HT-4 with the mechanism on, at 25 % speed.
4. Rename `placeholder-esp32` and the environment once nothing is a
   placeholder any more.
