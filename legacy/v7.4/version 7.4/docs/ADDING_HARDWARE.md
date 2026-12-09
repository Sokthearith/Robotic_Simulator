# Adding a motor driver, motor type or controller (v7.4)

The hardware choices in **Hardware control → Joint hardware & wiring** come from data, not from UI code:

| What | Where | Used by |
|---|---|---|
| Architectures, motor types, driver models, signals, tie-offs, limits, sources | `frontend/js/hw-arch.js` (`ARCHITECTURES`, `MOTOR_TYPES`, `DRIVER_MODELS`) | the panel, validation, wiring diagram |
| Microcontrollers and their pins (existing, pins / reserved / input-only / strapping) | `frontend/js/hw-catalog.js` (`BOARDS`) | pin selects, validation, sketch |
| What is sent to the board | `toDeviceConfig()` in `frontend/js/hw-catalog.js` | **Send to board**, sketch generator |
| Wiring diagram | `frontend/js/wiring-diagram.js` (`wiringModel`, `renderWiring`) | the panel |
| Firmware | `firmware/DCLabRobot` (same as `Arduino Library - Updated v0.4.0`) | the board |

## How the pieces fit

```
joint (draft, saved in the browser)                       board config (sent / read back)
  arch, motorType, driverModel, supplyV,  ── describes ──►  (studio only, not sent)
  levelShifter, motorFeedback, servo*, foc*, hall*
  driver, stepPin, dirPin, enPin, pwmPin,  ── toDeviceConfig ──►  drv: {type: odrive_can | stepdir | dc | servo | none, ...}
  in1Pin, in2Pin, servoPin, mencType, ...
```

A driver model only **describes** hardware. Its `firmware` field says which existing firmware path drives it:

| `firmware.driver` | Board config `drv.type` | Firmware class |
|---|---|---|
| `odrive_can` | `odrive_can` | `ODriveMotor` (CAN) |
| `stepdir` | `stepdir` | `LocalMotor::stepDir` |
| `pwm_dc` + `dcMode` `pwm_dir` / `in_in` | `dc` | `LocalMotor::dcPwmDir` / `dcInIn` |
| `servo` | `servo` | `LocalMotor::servo` (DCLabRobot 0.4.0) |
| `null` | – | not supported yet: the joint can be planned and drawn, but **Send to board** is blocked with the model's `unsupported` text |

Non-ODrive hardware never goes through ODrive commands: each `drv.type` has its own firmware class.

## Add a driver board (most common case)

Add one object to `DRIVER_MODELS` in `frontend/js/hw-arch.js`. Copy the closest existing entry and change it:

```js
{
    id: 'drv8833',                        // unique, never reuse
    label: 'Pololu DRV8833 carrier (channel A)',
    vendor: 'Pololu (TI DRV8833)',
    arch: 'mcu_driver',                   // can | mcu_driver | direct
    motors: ['dc'],                       // bldc | stepper | dc | servo
    firmware: { driver: 'pwm_dc', dcMode: 'in_in' },   // or null + unsupported: '...'
    logic: { label: '...', min: null, max: null, fromMcu: false, pin: null },   // inputHighMin: V if > 3.3 V matters
    motorSupply: { min: 2.7, max: 10.8, pin: 'VIN' },  // V, from the datasheet
    signals: [                            // what the MCU drives; field = joint key that stores the GPIO
        { id: 'in1', label: 'AIN1', driverPin: 'AIN1', kind: 'pwm', field: 'in1Pin', required: true },
        { id: 'in2', label: 'AIN2', driverPin: 'AIN2', kind: 'pwm', field: 'in2Pin', required: true },
    ],
    tieOffs: [{ pin: 'nSLEEP', to: 'VIN (pulled up on the carrier)' }],
    outputs: ['AOUT1', 'AOUT2'],          // motor terminals, in the order they are drawn
    notes: ['...'],
    source: 'https://www.pololu.com/product/2130',   // where the numbers come from
    verified: 'motor supply, pinout',     // what was checked against the source
},
```

Rules (checked by `node tests/hw_arch.test.mjs`):

1. **Only verified numbers.** Take pin names, logic levels and supply limits from the manufacturer's page or datasheet, put that URL in `source`, and say what you checked in `verified`. If a number is not documented, leave it `null` and explain in `notes` – do not guess.
2. **`kind`** decides which MCU pins are offered: `pwm` / `digital` need an output-capable pin, `input` allows input-only pins.
3. **`field`** must be one of `SIGNAL_FIELDS`. Reuse the existing firmware fields (`stepPin`, `dirPin`, `enPin`, `pwmPin`, `in1Pin`, `in2Pin`, `servoPin`) so `toDeviceConfig` already sends them.
4. **Logic level:** the ESP32 gives 3.3 V. If the driver needs more for a HIGH, set `logic.inputHighMin` – the studio then requires a level shifter.
5. **Direct architecture is only for motor modules with a built-in driver** (`MOTOR_TYPES[x].needsDriver === false`). Bare DC, stepper and BLDC motors are refused there by design.
6. Motor power always comes from a supply node, never from the MCU – the diagram test checks this for every entry.

Nothing else needs to change: the panel lists the new driver for its architecture and motor type, maps its pins, checks it, and draws it.

## Add a motor type

Add it to `MOTOR_TYPES` (`needsDriver`), give at least one driver model that lists it in `motors`, and add an icon in `MOTOR_ICONS` (`frontend/js/views/joint-hardware.js`).

## Add a new firmware path (a driver the library cannot drive yet)

Example: a BLDC driven by the MCU with field-oriented control (SimpleFOC Mini is already in the catalog with `firmware: null`).

1. Firmware: add a `LocalMotor::Kind` (or a new `Actuator`) and its JSON `drv.type` in `DCLabConfig.cpp` (check, create, serialize) – see how `servo` was added in 0.4.0. Add a HELLO capability.
2. `tools/simulated_board.py`: accept the type in `check_config` and simulate it.
3. `hw-catalog.js`: add the driver to `DRIVERS`, write it in `toDeviceConfig` / `fromDeviceConfig`, claim its pins in `validateDraft`, generate it in `generateSketch`.
4. `hw-arch.js`: set `firmware: { driver: '<new type>' }` on the model and remove `unsupported`.
5. Tests: `tests/hw_arch.test.mjs`, a Python test against the simulated board, and compile the examples with `arduino-cli` for ESP32, ESP32-S3 and ESP32-C3.

## Add a controller (MCU)

Add an entry to `BOARDS` in `frontend/js/hw-catalog.js` with its usable `gpios`, `inputOnly`, `reserved` (flash, USB) and `caution` (strapping) pins and default bus pins, from the board's datasheet. A board is only `supported: true` when the DCLabRobot library runs on it (ESP32 family today); others can be listed with `supported: false` so the studio explains why they cannot be sent to.

## Compatibility with configurations made before v7.4

Older drafts have no `arch` / `driverModel`. `ensureArch()` derives them from `driver`, using **generic** entries (`stepdir_generic`, `hbridge_pwm_dir`, `hbridge_in_in`, `odrive`, `servo_generic`) that add no new constraints, so the configuration sent to the board stays byte-for-byte the same (tested). The studio then suggests picking the exact driver to get its voltages checked. Changing the driver in the joints table re-syncs the description (`syncArchFromDriver`).

## Known limits

- Validation uses the catalog's documented limits; it cannot measure your actual wiring or supply.
- BLDC from MCU pins (SimpleFOC) is planning-only until a FOC firmware path exists.
- No CAN stepper driver is in the catalog yet.
- The MKS ODrive Mini's supply range is not in the catalog (no primary source was found); check the Makerbase documentation.
