# 🔧 Hardware setup: boards, pins and the sketch

Tell the app **which board** drives your robot, **how it is wired**, and
**which motor and encoder** each joint has. The app checks every pin, saves a
**hardware profile**, and writes the board's **Arduino sketch** for you.

```mermaid
flowchart LR
    C["📚 Catalog<br/>boards, CAN, drivers"] --> S["🧩 Setup<br/>a card per joint"]
    S -->|POST …/check| P["⚠️ Problems<br/>in plain words"]
    S -->|PUT …/profiles/name| F["💾 Profile<br/>~/.robotic_simulator/profiles"]
    S -->|POST …/sketch| K["📝 Sketch<br/>RoboSim.h, for the board"]
    S -->|POST …/wiring| W["🔌 Wiring<br/>a diagram per joint"]
```

> **Status (Phase 6, [ADR-0019](adr/0019-editor-files-and-hardware-setup.md)).**
> ✅ Backend (P6-T9): the catalog, the pin checks, saving profiles and the
> sketch generator, with tests; the owner's bench sketch equals a golden file,
> and every generated sketch compiles against the real
> [simple Arduino API](ARDUINO_API.md) on the PC (and builds and runs there
> with PlatformIO).
> ✅ The setup page in the robot editor (P6-T10): for the owner's bench it
> gives a profile and a sketch equal to the golden files.
> 🟡 On a real board: nobody has flashed a generated sketch yet (agents never
> flash; the owner's bench test is HT-20 in [HARDWARE_TESTS.md](HARDWARE_TESTS.md)).
>
> **Phase 7 (area E, setup v2).** ✅ Driver models (`models.yaml`: 16 boards
> and servos with their datasheet limits, plus generic entries), the
> architecture × motor table, the supply, level-shifter and servo checks,
> a sketch per supported model (golden files), the wiring diagram
> (`POST hardware/wiring`, drawn as SVG per joint) and collapsible panels on
> the page, with tests. 📋 The SimpleFOC Mini is listed as *planned*: no
> firmware driver runs it yet, so it blocks saving and the sketch.
> 🟡 The sketch's `Servo`, `PwmHBridge::inIn`, `As5047`, `As5600`,
> `.jointEncoder(...)` and `robot.addEncoder(...)` follow the Phase 7 names
> of the simple API; until the firmware has them all, such a sketch may not
> build. Owner's bench profiles and sketch: unchanged.
> How to add a driver: [ADDING_HARDWARE.md](ADDING_HARDWARE.md).

## Use the setup page

1. Start the app and pick your robot. Open the **Hardware** place in the
   left rail and press **Open the hardware setup** (or go to `/#/hardware/setup`).
2. The setup opens on the view. Fill in the board card: board, link and, for
   CAN, the back end, bit rate, crystal and pins (**Add another board** if
   your robot has more than one).
3. Fill in a card per joint: board and channel, then **architecture**
   (a CAN drive, a driver on the board's pins, a servo wired straight to
   the board, or an encoder only), **motor** (greyed out when that
   architecture can't drive it, with the reason under the list) and
   **driver**. The driver card shows its logic and supply ranges, its
   motor terminals and where the numbers come from. Then the motor supply,
   a level shifter when a 5 V-logic driver meets a 3.3 V board, an RC
   servo's pulse range, travel and park angle, the firmware driver and
   encoder (set by the driver; change them only for an unusual setup),
   pins, gear ratio and direction. If a board is connected, the cards offer
   only what its channels report.
4. Each joint card ends with its **wiring diagram**: every wire from the
   board, the supplies and the encoder, coloured by kind (legend below it),
   a pin you haven't chosen as a dashed red wire, the same wiring as a text
   list for screen readers, and **Download SVG**. Motor power always comes
   from a supply, never from the board.
5. Boards and joints are panels: click a title (or press Enter on it) to
   close it down to one line, or use **Open all** / **Close all**. The page
   remembers which were open.
6. Problems show in plain words next to their field. Fix them all.
7. **Save profile** writes it to `~/.robotic_simulator/profiles/`;
   **Download sketch** gives you the board's Arduino sketch. Set the
   `FILL IN` values (such as the ODrive current limit) before you upload it.

The rest of this page explains what each field means and how the checks work.

---

## What you pick, per joint

| Field | Where it goes in the profile | Example (the owner's bench) |
|---|---|---|
| Board | `devices[].board.id` | `firebeetle2_esp32e` |
| Link | `devices[].board.link` | `usb` |
| CAN back end, bit rate, crystal, pins | `devices[].board.can` | MCP2515, 250 kbit/s, 8 MHz, CS 5 |
| Motor driver | `devices[].channels[].motor.type` | `odrive_can` |
| CAN node id | `devices[].channels[].motor.node_id` | `2` |
| Encoder | `devices[].channels[].encoder.type` | `odrive` |
| Driver and encoder pins | `devices[].board.channels[].pins` | (an ODrive has none) |
| Driver (Phase 7) | `devices[].channels[].driver_model`, only when it isn't the generic one | `tmc2209` |
| Motor supply (V) | `devices[].channels[].supply_v` | `24` |
| Level shifter fitted | `devices[].channels[].level_shifter: true` | (BTS7960 on an ESP32) |
| The drive's motor encoder | `devices[].channels[].motor_feedback` | `abz` |
| RC servo pulse range, travel, park | `devices[].channels[].servo` | `{min_us: 500, max_us: 2400, range: 180deg, park: 0deg}` |
| Gear ratio, direction | `mapping.<joint>` | `gear_ratio: 100` |

A profile that uses none of the Phase 7 fields is still written as
`hardware-profile/0.1`, byte for byte as before: a channel without
`driver_model` means its firmware driver's generic entry, which adds no
checks. One field makes it `hardware-profile/0.2`.

When a board is connected, the setup offers what its `CAPABILITIES` say;
otherwise it offers the catalog. The **frontend never names a board**: it
shows the catalog the backend sends.

---

## The profile's `board` block

A hardware profile ([HARDWARE_ABSTRACTION.md §5](HARDWARE_ABSTRACTION.md))
may give each device a `board` block. It says how the board is built. It is
**informational**: nothing in it is ever sent to the device. It feeds the pin
checks and the sketch. The JSON Schema is
[`docs/schema/hardware-profile-0.1.json`](schema/hardware-profile-0.1.json).

```yaml
schema: hardware-profile/0.1
robot: two_link_arm
devices:
  - name: bench
    transport: {type: serial, port: auto, match_vid_pid: "1A86:7523", baud: 921600}
    channels:
      - ch: 0
        motor: {type: odrive_can, node_id: 2}   # CAN node 2
        encoder: {type: odrive}                 # the ODrive's own encoder
    board:
      id: firebeetle2_esp32e        # a board of the catalog
      link: usb                     # usb or wifi
      can:
        backend: mcp2515            # twai or mcp2515
        bitrate: 250000             # bit/s
        crystal_hz: 8000000         # the MCP2515 module's crystal
        transceiver: MCP2515        # optional: the chip, for its warnings
        pins: {cs: 5, sck: 18, miso: 19, mosi: 23}
      channels:
        - ch: 0
          pins: {}                  # step, dir, en, pwm, in2, enc_a, enc_b…
mapping:
  shoulder: {device: bench, channel: 0, gear_ratio: 100, direction: 1, zero_offset: "0deg"}
  elbow: null                       # no second drive on this bench
```

| Key | Meaning |
|---|---|
| `id` | The board's id in the catalog (below) |
| `link` | `usb` (default) or `wifi` |
| `can.backend` | `twai`: the ESP32's own CAN with a transceiver on `tx` and `rx`. `mcp2515`: an SPI module on `cs` (+ `sck`, `miso`, `mosi`, optional `int`) |
| `can.bitrate` | 125000, 250000, 500000 or 1000000 bit/s (an ODrive's default is 250000) |
| `can.crystal_hz` | MCP2515 only: 8000000, 16000000 or 20000000 (printed on the module's can) |
| `can.transceiver` | Optional: `SN65HVD230`, `TJA1051T/3`, `MCP2562`, `TJA1050`, `MCP2515` |
| `can.pins` | Pin role → GPIO |
| `channels[].ch` | A channel of this device |
| `channels[].pins` | Pin role → GPIO for that channel's driver and encoder |

With the simple Arduino API the MCP2515 is always on **SCK 18, MISO 19,
MOSI 23** (the ESP32's SPI pins). You may leave them out; any other value is
an error.

---

## The catalog

The catalog is data in
[`backend/src/robotic_simulator/hardware/catalog/`](../backend/src/robotic_simulator/hardware/catalog/):
`boards.yaml`, `links.yaml`, `can.yaml`, `drivers.yaml`, `encoders.yaml` and
(Phase 7) `models.yaml`. The ESP32 boards were ported from the owner's v6
prototype (`hw-catalog.js`), the driver models from v7.4 (`hw-arch.js`). A
board's `logic_v` (3.3 V unless given; the Mega is 5 V) decides the
level-shifter check.

| Board (`id`) | Sketch | CAN back ends | Notes |
|---|---|---|---|
| ESP32 DevKit (`esp32_devkit`) | ✅ tested in CI | TWAI, MCP2515 | The simple API's reference board |
| FireBeetle 2 ESP32-E (`firebeetle2_esp32e`) | ✅ tested in CI (as an ESP32) | TWAI, MCP2515 | The owner's bench ([page](boards/esp32-can-odrive.md)) |
| ESP32-S3 (`esp32_s3_devkitc`) | 🟡 untested | TWAI | No GPIO 23, so no MCP2515 with the simple API |
| ESP32-C3 (`esp32_c3_devkitm`) | 🟡 untested | TWAI | No pulse counter: A/B encoders may not work |
| Arduino Mega 2560 (`arduino_mega2560`) | — its own firmware | none | Encoders on interrupt pins 2, 3, 18–21 ([page](boards/arduino-mega2560.md)) |
| Raspberry Pi Pico (`rp2040_pico`) | — its own firmware | none | [page](boards/rp2040-pico.md) |
| STM32 Nucleo-F446RE (`stm32_nucleo_f446re`) | — its own firmware | none | Pins have port names (PB10): not checked yet ([page](boards/stm32-nucleo-f446re.md)) |

**Drivers** (the motor and encoder types each reports, as in
[ARDUINO_API.md](ARDUINO_API.md#where-the-gear-ratio-and-the-limits-go)):

| Driver (`id`) | `motor.type` + `encoder.type` | Pins | Settings |
|---|---|---|---|
| ODrive / MKS ODrive Mini (`odrive_can`) | `odrive_can` + `odrive` | none (the CAN bus) | `node_id` 0–63, required |
| Step/dir stepper (`step_dir`) | `stepper_open_loop` + `step_count`, or `stepper_closed_loop` + `quadrature` | `step`, `dir`, `en`? (+ `enc_a`, `enc_b`) | `steps_per_rev`, `microsteps`; `cpr` for the encoder |
| DC motor on an H-bridge (`pwm_hbridge`) | `dc` + `quadrature`, `as5047_spi` or `as5600` | `pwm`, `dir` (IN1), `in2`?, `en`?, or `in1` + `in2` (dual PWM); + the encoder's | `cpr`, required for `quadrature` |
| RC servo (`rc_servo`) | `rc_servo` + `commanded` | `signal` | the `servo` block |
| Encoder only (`encoder_only`) | `none` + `quadrature`, `as5047_spi` or `as5600` | the encoder's | — |

The step/dir driver also takes `stepper_closed_loop` with an AS5047 (SPI:
`cs`, the bus pins shared) or an AS5600 (I²C, shared). A **joint encoder**
(`encoder2`, on the joint's output) uses the same pins prefixed `joint_`
(`joint_enc_a`, `joint_cs`).

**Driver models** (`models.yaml`): what the user picks. Each names its
architecture, motor, the firmware driver that runs it, its logic and motor
supply ranges, the pins the board drives (with the driver's own names),
tie-offs, notes, a `source` and what was `verified` against it. Numbers come
only from the datasheet or the maker's page.

| Driver | Architecture | Motor | Firmware driver | Motor supply |
|---|---|---|---|---|
| ODrive v3.x / MKS ODrive Mini (`odrive`) | CAN | BLDC | `odrive_can` | see the drive's docs |
| Pololu A4988 (`a4988`) | on the board's pins | stepper | `step_dir` | 8–35 V |
| Pololu DRV8825 (`drv8825`) | on the board's pins | stepper | `step_dir` | 8.2–45 V |
| BTT TMC2209 V1.3 (`tmc2209`) | on the board's pins | stepper | `step_dir` | 5.5–28 V |
| TB6612FNG, channel A (`tb6612fng`) | on the board's pins | DC | `pwm_hbridge` (IN1/IN2) | 4.5–13.5 V |
| Adafruit DRV8871 (`drv8871`) | on the board's pins | DC | `pwm_hbridge` (IN1/IN2) | 6.5–45 V |
| Cytron MD10C (`md10c`) | on the board's pins | DC | `pwm_hbridge` (PWM/DIR) | 5–30 V |
| L298N, channel A (`l298n`) | on the board's pins | DC | `pwm_hbridge` | up to 46 V |
| BTS7960 "IBT-2" (`bts7960`) | on the board's pins | DC | `pwm_hbridge` (RPWM/LPWM) | 6–27 V; 5 V logic: level shifter |
| SimpleFOC Mini (`simplefoc_mini`) | on the board's pins | BLDC | 📋 planned | — |
| TowerPro SG90 (`servo_sg90`) | direct | RC servo | `rc_servo` | 4.8–6 V |
| TowerPro MG996R (`servo_mg996r`) | direct | RC servo | `rc_servo` | 4.8–6.6 V |

Plus the generic entries, one per firmware driver (`step_dir_generic`,
`hbridge_generic`, `hbridge_in_in_generic`, `servo_generic`, `encoder_only`;
the ODrive is its own driver's): no numbers, so no supply checks. The
**architecture × motor table** (`pairs` in the catalog) blocks what can't
work, with the reason: a stepper, DC or BLDC motor straight on the board's
pins ("they give a few milliamps of logic signal, not motor current"), an RC
servo behind a separate driver ("it has its driver built in"), a motor on an
encoder-only joint. A pair the catalog simply has no driver for yet says so.

---

## The pin checks

`POST /api/editor/hardware/check` reads every `board` block and answers a list
of problems. Each has a `level`, a `path` into the profile, the `pin` when
there is one, and a `message` in plain words.

| Rule | Level | Example message |
|---|---|---|
| The GPIO exists on the board | ❌ error | `Channel 0 (shoulder) STEP: GPIO 24 doesn't exist on the ESP32 DevKit` |
| Not reserved (flash chip, the USB serial port) | ❌ error | `MCP2515 CS: GPIO 6 is used by the flash chip: pick another pin` |
| An output isn't on an input-only pin | ❌ error | `MCP2515 CS: GPIO 34 is input-only, so it can't drive an output: pick another pin` |
| No pin is used twice | ❌ error | `SPI SCK: GPIO 18 is already used by MCP2515 CS` |
| Encoders on interrupt pins (boards that need it) | ❌ error | `… pin 30 isn't an interrupt pin; encoders on the Arduino Mega 2560 need one of 2, 3, 18, 19, 20 or 21` |
| Every required pin and setting is given | ❌ error | `channel 0 (shoulder) needs its CAN node id: motor.node_id (0 to 63)` |
| Every ODrive has its own node id | ❌ error | `CAN node id 2 is used by channel 0 (shoulder) and channel 1 (elbow): …` |
| An ODrive has a CAN bus; the board can run that back end and link | ❌ error | `the ESP32-S3 … can't run the CAN back end 'mcp2515' (it offers: twai)` |
| Bit rate and crystal are ones the hardware runs | ❌ error | `crystal_hz 12000000 isn't an MCP2515 crystal: use 8000000, 16000000 or 20000000` |
| A strapping pin | ⚠️ warning | `EN: GPIO 12 is a strapping pin (it sets the flash voltage); …` |
| A 5 V signal into a 3.3 V pin (MCP2515 MISO, TJA1050 RX) | ⚠️ warning | `Most MCP2515 modules run at 5 V, so their SO (MISO) line puts out 5 V: …` |
| Something skipped (STM32 pins, a CAN bus nobody uses) | ℹ️ info | `pins on the STM32 Nucleo-F446RE aren't checked yet: …` |
| The driver model exists and runs on the channel's firmware driver | ❌ error | `… the Pololu A4988 carrier runs on step_dir, not pwm_hbridge` |
| A planned driver | ❌ error | `channel 0 (shoulder): the SimpleFOC Mini (DRV8313) is planned only. …` |
| The supply is inside the driver's range | ❌ error | `channel 0 (shoulder): 60 V is above the BIGTREETECH TMC2209 V1.3's VM maximum of 28 V` |
| A named driver without `supply_v` | ⚠️ warning | `… give the motor supply voltage (supply_v) to check it against …` |
| 5 V logic on a 3.3 V board needs `level_shifter: true` | ❌ error | `… needs at least 3.5 V for a logic high, and the ESP32 DevKit gives 3.3 V: fit a … level shifter …` |
| An RC servo has its `servo` block, inside the servo's pulse range, travel 1–360° | ❌ error | `… pulses of 100 to 2400 µs are outside the TowerPro SG90 micro servo's 500 to 2400 µs` |
| The encoder goes with the motor | ❌ error | `… goes with encoder 'quadrature', 'as5047_spi' or 'as5600', not 'odrive'` |
| A joint encoder is A/B, AS5047 or AS5600; an ODrive's loop can't follow it | ❌ error | `pid_source: joint` on an ODrive |

Bus pins (SPI SCK/MISO/MOSI, I²C SDA/SCL) may be shared by an encoder and
the MCP2515: they are one bus, not a pin used twice.

The owner's bench gets **no errors** and two warnings: the MCP2515's 5 V MISO
line, and GPIO 5 being a strapping pin (fine for a chip-select, which idles
high). The profile's own problems (the profile loader's, and the robot's when
`robot` names one) come first, as errors.

---

## The sketch

`POST /api/editor/hardware/sketch` writes the board's sketch with the
[simple Arduino API](ARDUINO_API.md): one `robot.addJoint(...)` per channel,
**in channel order** (the board numbers joints in `addJoint` order), named
after the joint the profile maps to it. Save it as `<filename>` inside a folder
of the same name (the Arduino IDE wants that), fill in what it marks
**FILL IN**, and upload it.

The owner's bench gives
[`backend/tests/data/sketch/owner_bench.ino`](../backend/tests/data/sketch/owner_bench.ino):

```cpp
#include <RoboSim.h>

// FILL IN before you upload: each ODrive's current limit, in amps. (…)
const float SHOULDER_CURRENT_LIMIT_A = 0.0f;  // FILL IN: CAN node 2's current_lim (A)

CanBus can = CanBus::mcp2515(5, 250000, 8000000);  // CS pin, bit/s, crystal (Hz)

void setup() {
  robot.addJoint("shoulder", ODrive(can, 2).currentLimit(SHOULDER_CURRENT_LIMIT_A));  // channel 0
  robot.begin();  // USB serial, 921600 baud
}

void loop() { robot.update(); }
```

> ⚠️ **The ODrive's current limit is yours to fill in.** Only odrivetool knows
> it (`odrv0.axis0.motor.config.current_lim`): put that value, or a lower one,
> in the constant. The app never guesses a current. Until you do, the
> constant is `0.0f` and the board **doesn't start**: it prints
> `ODrive: currentLimit() must be a current above 0 A` every 2 seconds. A test
> builds and runs the golden sketch on the PC to prove it.

What the sketch **never** holds: the gear ratio, the joint limits, the
direction and the gains. They stay in the robot file and the profile, and the
app sends them when it connects ([SAFETY.md](SAFETY.md)). Wi-Fi sketches read
your network's name and password from `wifi_secrets.h`, as the library's
`03_WiFi` example does.

Boards with their own firmware (the Mega, the Pico, the STM32) get no sketch:
the answer says which firmware build to use instead.

**Per driver model (Phase 7).** Each supported model has a golden sketch in
[`backend/tests/data/sketch/`](../backend/tests/data/sketch/) (`<model>.ino`).
What changes is the joint's line and its wiring comment, which names the
driver and its pins (`Pololu A4988 carrier: STEP -> GPIO 26, …`):

| Driver | `addJoint` line |
|---|---|
| Step/dir (A4988, DRV8825, TMC2209) | `StepDir(26, 27, 25)`, + `Quadrature(…)`, `As5047(cs)` or `As5600()` |
| PWM + DIR H-bridge (MD10C, L298N) | `PwmHBridge(pwm, dir)` |
| Dual-PWM H-bridge (TB6612FNG, DRV8871, BTS7960) | `PwmHBridge::inIn(in1, in2).frequency(20000)` |
| RC servo | `Servo(pin, min_us, max_us, range_deg)` |
| Encoder only | `robot.addEncoder("name", Quadrature(…))` |
| A joint encoder | `.jointEncoder(As5600())` on the driver |

`pid_source` travels in `CONFIGURE_JOINT`, not in the sketch. A planned
driver has no sketch.

---

## The routes

All under `/api/editor/`. Bodies are JSON; refusals have a plain-words
`detail`; bodies over 2 MB answer 413.

| Route | Body | Answer |
|---|---|---|
| `GET hardware/catalog` | — | The catalog: `boards` (each with every pin, its roles and why to avoid it, and `logic_v`), `links`, `can_backends`, `bitrates`, `transceivers`, `drivers`, `encoders`; Phase 7: `architectures`, `motor_kinds`, `models`, `pairs` |
| `POST hardware/check` | `{"profile": {...}}` | 200 `{"problems": [...]}` |
| `PUT profiles/{name}` | `{"profile": {...}}` | 201 (new) or 200 (replaced) `{"name", "file", "problems"}` (warnings only). 422 when the name breaks the rules (`[a-z0-9_-]{1,64}`) or the profile has an error |
| `POST hardware/sketch` | `{"profile": {...}, "device"?: "bench"}` | 200 `{"filename", "text", "problems"}`. 422 when the profile has an error or the board has no sketch |
| `POST hardware/wiring` | `{"profile": {...}, "device": "arm", "channel": 0}` | 200 `{"title", "architecture", "nodes": [{id, kind, label, pins, col, row, note}], "wires": [{from, to, kind, label, missing}], "notes"}` (`from`/`to` are `"<node>:<pin>"`). 400 for a missing field, 422 when the profile doesn't load or has no such channel |

Profiles are saved in the user data folder,
`~/.robotic_simulator/profiles/<name>.yaml` (`ROBOTIC_SIMULATOR_HOME` moves
it), atomically. A saved profile is an ordinary one: load it with
`load_profile` and use it with `use_profile`.

---

## Add a board

1. Add an entry to `hardware/catalog/boards.yaml`. Copy a similar board, or
   write `extends: esp32_devkit` and change only what differs (`title`,
   `doc`, `notes`, pins).
2. List its `gpios`, `input_only`, `reserved` (an error: flash, USB serial),
   `strapping` and `caution` pins (warnings) from its datasheet. Ranges like
   `6-11` are fine. Write each reason so it reads after "GPIO 6 is …".
3. Set `simple_api`: `tested` only if CI builds the simple API for it,
   `untested` if it is an ESP32 nobody has tried, `no` if it has its own
   firmware port.
4. Run `pytest backend/tests/test_hw_catalog.py backend/tests/test_sketch.py`:
   a broken entry fails with the file and the field.
5. Nothing else changes: the setup page shows the new board by itself.

A new **driver model** (a driver board or servo the firmware already runs) is
only a `models.yaml` entry: [ADDING_HARDWARE.md](ADDING_HARDWARE.md). A new
**firmware driver** or **encoder** also needs the simple API to support it
(`firmware/lib/RoboSimDevice/src/easy/`) and a case in
`hardware/sketch.py`.
