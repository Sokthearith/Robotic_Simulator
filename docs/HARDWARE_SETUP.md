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

## Use the setup page

1. Start the app and open **`/editor.html`** (the *Robot editor* link in the
   main app). Pick or open your robot.
2. Open the **Hardware** tab. Fill in the board card: board, link and, for
   CAN, the back end, bit rate, crystal and pins (**Add another board** if
   your robot has more than one).
3. Fill in a card per joint: board, channel, driver, encoder, CAN node id,
   pins, gear ratio and direction. If a board is connected, the cards offer
   only what its channels report.
4. Problems show in plain words next to their field. Fix them all.
5. **Save profile** writes it to `~/.robotic_simulator/profiles/`;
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
| Gear ratio, direction | `mapping.<joint>` | `gear_ratio: 100` |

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
`boards.yaml`, `links.yaml`, `can.yaml`, `drivers.yaml`, `encoders.yaml`. The
ESP32 boards were ported from the owner's v6 prototype (`hw-catalog.js`).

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
| DC motor on an H-bridge (`pwm_hbridge`) | `dc` + `quadrature` | `pwm`, `dir` (IN1), `in2`?, `en`?, `enc_a`, `enc_b` | `cpr`, required |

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

---

## The routes

All under `/api/editor/`. Bodies are JSON; refusals have a plain-words
`detail`; bodies over 2 MB answer 413.

| Route | Body | Answer |
|---|---|---|
| `GET hardware/catalog` | — | The catalog: `boards` (each with every pin, its roles and why to avoid it), `links`, `can_backends`, `bitrates`, `transceivers`, `drivers`, `encoders` |
| `POST hardware/check` | `{"profile": {...}}` | 200 `{"problems": [...]}` |
| `PUT profiles/{name}` | `{"profile": {...}}` | 201 (new) or 200 (replaced) `{"name", "file", "problems"}` (warnings only). 422 when the name breaks the rules (`[a-z0-9_-]{1,64}`) or the profile has an error |
| `POST hardware/sketch` | `{"profile": {...}, "device"?: "bench"}` | 200 `{"filename", "text", "problems"}`. 422 when the profile has an error or the board has no sketch |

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

A new **driver** or **encoder** also needs the simple API to support it
(`firmware/lib/RoboSimDevice/src/easy/`) and a case in
`hardware/sketch.py`.
