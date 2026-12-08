# ➕ Adding a driver board or servo

A **driver model** is a driver board or servo you can pick in the hardware
setup (a TMC2209, an MD10C, an SG90…). Adding one is **one YAML entry** in
[`backend/src/robotic_simulator/hardware/catalog/models.yaml`](../backend/src/robotic_simulator/hardware/catalog/models.yaml)
when the firmware already runs that kind of driver. The setup page, the
checks, the wiring diagram and the sketch pick it up by themselves: the
frontend never names a driver.

> **Status (Phase 7, area E).** ✅ The catalog, its checks and the tests
> below. Background: [HARDWARE_SETUP.md](HARDWARE_SETUP.md).

## 1. Find the firmware driver it runs on

| The board drives it with | `firmware:` | `architecture:` | `motor_kind:` |
|---|---|---|---|
| CAN (an ODrive-style drive) | `odrive_can` | `can` | `bldc` |
| STEP + DIR (+ EN) | `step_dir` | `mcu_driver` | `stepper` |
| PWM + DIR, or two PWM inputs (IN1/IN2) | `pwm_hbridge` | `mcu_driver` | `dc` |
| One servo pulse | `rc_servo` | `direct` | `rc_servo` |

None fits? Then it needs a new firmware driver first (the simple API in
`firmware/lib/RoboSimDevice/src/easy/`, an entry in `drivers.yaml` and a case
in `hardware/sketch.py`). Until then you may still list it with
`firmware: null` and `planned: <why>`: it shows as *planned* and blocks
saving and the sketch.

## 2. Write the entry

Copy the closest entry and change what differs. The fields are listed at the
top of `models.yaml`; the ones that matter most:

```yaml
  - id: drv8825                 # lower case; the profile's driver_model
    title: Pololu DRV8825 carrier
    vendor: Pololu (TI DRV8825)
    architecture: mcu_driver
    motor_kind: stepper
    firmware: step_dir
    logic: {pin: null, min: null, max: null, from_mcu: false,
            note: No logic supply pin (an internal regulator); 3.3 V and 5 V inputs work.}
    motor_supply: {pin: VMOT, min: 8.2, max: 45}
    signals:                    # the pins the board drives, with the driver's names
      - {role: step, title: STEP, driver_pin: STEP, kind: pwm, direction: out, required: true}
      - {role: dir, title: DIR, driver_pin: DIR, kind: digital, direction: out, required: true}
      - {role: en, title: ENBL (active low), driver_pin: ENBL, kind: digital, direction: out}
    outputs: [A1, A2, B1, B2]   # the motor terminals
    tie_offs:
      - {pin: RST and SLP, to: pull them up (connect together) so the driver is awake}
    notes:
      - Set the current limit (VREF) before you connect the motor.
    source: https://www.pololu.com/product/2133
    verified: motor supply range, EN polarity, 3.3 V inputs
```

- **Numbers come only from the datasheet or the maker's page** in `source`.
  Write in `verified` which ones you checked. A number you can't find is
  `null`, with a `note` saying where to look; never guess one.
- `logic.input_high_min`: give it when the inputs need more than the board's
  3.3 V to read high (a 5 V-logic module). The setup then asks for a level
  shifter on 3.3 V boards.
- `signals` roles must be ones the firmware driver knows (`step`, `dir`,
  `en`; `pwm`, `dir`, `in2`; or `in1` + `in2` with `pwm_hz` for dual-PWM
  H-bridges; `signal` for a servo). Leave `signals` out to use the firmware
  driver's own.
- A servo also has `servo: {min_us, max_us, range_deg}` from its datasheet.
- `default: true` is only for a firmware driver's one generic entry (what a
  channel without `driver_model` means). Don't set it on a real product.

## 3. Run the tests

```bash
.venv/bin/pytest backend/tests/test_hw_catalog_v2.py backend/tests/test_wiring.py backend/tests/test_sketch_v2.py -q
```

A broken entry fails with the file, the model and the field. The tests also
check, for **every** model, that each number has a source, that the
architecture × motor pair is allowed, that the wiring diagram powers the
motor from a supply (never the board), and that a supported model's sketch
equals its golden file. A new supported model has no golden file yet; write
it, read it, and commit it:

```bash
PYTHONPATH=backend/src:backend/tests .venv/bin/python backend/tests/test_sketch_v2.py   # backend/tests/data/sketch/<id>.ino
PYTHONPATH=backend/src:backend/tests .venv/bin/python backend/tests/test_wiring.py      # the frontend's catalog fixture
npm --prefix frontend test
```

The owner's bench (`owner_bench.ino`) must stay byte-identical: if it
changes, something else is wrong.
