# DCLabRobot – Arduino library for DC_LAB Robotic Studio (v0.4.0)

Lets an ESP32, ESP32-S3 or ESP32-C3 talk to the studio over USB-C. It reads encoders, drives motors and streams every joint to the website. A motor can be:

- an **ODrive / MKS ODrive Mini** axis on a **CAN bus** (the ODrive runs its own control loop), or
- **without CAN** – a **Step/Dir stepper driver** or a **DC motor on an H-bridge** wired straight to ESP32 pins. The ESP32 reads the motor encoder itself and runs the **PID at 1 kHz** (`LocalMotor`).

Each joint can have two encoders – one on the **motor shaft** and one on the **joint output** (after the gearbox). Both positions are sent to the studio, so its **Motor lab** can compare them (backlash, slip, missed steps, wrong gear ratio).

## Install
1. In Arduino IDE: **Library Manager** → install **ArduinoJson** (version 7) and **autowp-mcp2515** (needed to compile even if you don't use CAN).
2. Get this library in one of these ways:
   - in the studio: **Hardware connection → Hardware control → Arduino library (.zip)**, then **Sketch → Include Library → Add .ZIP Library**, or
   - copy the `DCLabRobot` folder into `Documents\Arduino\libraries` (replace the old one).
3. In **Tools → Board**, select an ESP32 board.

## Option A – configure it on the website (2 lines of code)
```cpp
#include <DCLabRobot.h>
void setup() { robot.begin(921600); }
void loop()  { robot.update(); }
```
Upload once. In the studio, set the microcontroller, pins, encoders and the motor driver of each joint (ODrive CAN ID, or ESP32 pins + motor encoder + PID gains), then press **Send to board**. The board checks the configuration, saves it in flash and restarts.

## Option B1 – ODrive on CAN, declared in code
```cpp
#include <DCLabRobot.h>

CanBus can(5, 4, 500000);                            // TX pin, RX pin, bit/s
ODriveMotor base(can, 0);                            // CAN node id 0
Encoder joint1 = Encoder::quadrature(32, 33, 4000);  // A, B, counts/rev (4 x lines)

void setup() {
  robot.begin(921600);
  robot.addJoint("base", base, joint1)               // + encoder on the joint output
      .gearRatio(10).limitsDegrees(-90, 90);
}

void loop() {
  robot.update();                       // sends positions to the studio automatically
}
```

## Option B2 – no CAN: the ESP32 drives the motor and runs the PID
```cpp
#include <DCLabRobot.h>

Encoder motorEnc = Encoder::as5047(15);                   // motor shaft (SPI CS)
Encoder jointEnc = Encoder::as5600();                     // joint output (I2C)
LocalMotor arm   = LocalMotor::stepDir(25, 26, 27, 3200); // STEP, DIR, EN (-1 = none), steps per motor turn

Encoder wristEnc = Encoder::quadrature(34, 35, 1200);     // DC gear motor encoder
LocalMotor wrist = LocalMotor::dcPwmDir(32, 33);          // PWM, DIR  (or LocalMotor::dcInIn(in1, in2))

void setup() {
  robot.begin(921600);
  arm.encoder(motorEnc).pid(20, 0, 0).feedForward(1.0);   // stepper: output = motor rad/s
  wrist.encoder(wristEnc).pid(0.5, 0.8, 0.01)             // DC: output = PWM duty
       .integralLimit(0.4).outputLimit(0.9);

  robot.addJoint("arm", arm, jointEnc).gearRatio(5).limitsDegrees(-120, 120)
      .maxVelocity(3.0).maxAcceleration(20.0).followingError(0.3);
  robot.addJoint("wrist", wrist).gearRatio(30).limitsDegrees(-170, 170);
}

void loop() {
  robot.update();                       // runs the 1 kHz PID - keep loop() free of long delay()
}
```
- **Stepper without a motor encoder** runs open loop (counted steps). Add a joint encoder and the Motor lab shows any missed steps.
- **DC motor** always needs an encoder: a motor encoder, or the joint encoder with `.feedback(Feedback::Joint)`.
- **`.feedback(Feedback::Joint)`** closes the loop on the joint encoder (removes backlash from the final position, but needs gentler gains).
- Up to **4** ESP32-driven motors per board (each uses an LEDC timer). Mixing them with ODrive joints on CAN is fine.
- The studio's **Generate Arduino sketch** button writes this code for you, and the **Motor lab** tunes the gains live (Apply / Save / Copy as code).

## RC servos (0.4.0) – the "direct" architecture

An RC servo has its own driver and position loop, so the ESP32 only sends the 50 Hz pulse:

```cpp
LocalMotor pan = LocalMotor::servo(18, 1000, 2000, PI / 2);   // signal pin, pulse min / max (us), travel (rad)
robot.addJoint("pan", pan).limitsDegrees(-45, 45);
```

Wiring: signal → GPIO, servo V+ → a **separate 5–6 V supply** rated for its stall current, servo GND → supply GND **and** ESP32 GND. Never power a servo (or any motor) from the ESP32 pins. The servo gives no feedback: its position is the commanded angle (add a joint encoder to measure it). No pulses are sent while the joint is disabled; when enabled it goes to the last commanded angle (0 = centre after power-up). Web config: `"drv": {"type": "servo", "pin": 18, "min_us": 1000, "max_us": 2000, "range": 1.5708}`. Counts as one of the 4 ESP32-driven motors (one LEDC timer).

## Calibration (0.3.1) – use the studio's Calibration wizard
The wizard (Hardware control → **Calibrate**) checks every joint and saves the result on the board, without a restart:
- **Direction test** (`TEST_DIR`): a short open-loop move of an ESP32-driven motor; the studio tells you whether the motor, the motor encoder or the joint encoder is reversed and fixes it.
- **Live calibration** (`SET_CAL`): gear ratio, joint direction, motor / encoder reverse, zero, limits and power-on pose are applied at once and, with *Save*, written into the stored web configuration.
- **Zero after power-up:**
  - absolute joint encoder (AS5047 / AS5600 on the joint): the stored encoder zero (`enc.zero`) gives the true angle at every start; the motor side is aligned to it at startup and at every enable (this also removes missed steps of an open-loop stepper);
  - otherwise a **power-on pose** (`home`): the joint is assumed to be at that angle when the board starts (against an end stop, a pin or a mark).

In a sketch, the same values are:
```cpp
robot.addJoint("arm", arm, armEnc).gearRatio(5.2).limitsDegrees(-120, 120);   // absolute joint encoder
armEnc.setZeroOffset(-0.4821);                    // calibrated zero ("Copy as sketch code" in the wizard)
robot.addJoint("wrist", wrist).gearRatio(30).homeDegrees(15);                  // power-on pose
```

## CAN hardware: built-in CAN or an MCP2515 module
| Hardware | Code | Pins |
|---|---|---|
| ESP32 built-in CAN (TWAI) + transceiver (SN65HVD230, TJA1051T/3, MCP2562, ...) | `CanBus can(5, 4, 500000);` | TX, RX |
| MCP2515 SPI module (blue MCP2515 + TJA1050 board) | `CanBus can = CanBus::mcp2515(5, 250000, 8000000);` | CS + SPI (SCK/MISO/MOSI via `Encoder::setSpiPins`) |

- **MCP2515 crystal:** the third number is the crystal printed on the module (8.000 = 8 MHz, 16.000 = 16 MHz). A wrong value makes the bit rate wrong, and nothing is received.
- **5 V MISO:** most MCP2515 boards run at 5 V, so their SO (MISO) line outputs 5 V, while the ESP32 is rated for 3.3 V. A 1 kΩ / 2 kΩ divider on MISO is the safe fix.

## Examples
| Example | Hardware |
|---|---|
| `01_WebConfigured` | anything – configured from the website |
| `02_Encoders` | encoders only |
| `03_TwoODriveCAN` | two MKS ODrive Minis on CAN |
| `04_ODrivePlusJointEncoder` | ODrive + an encoder on the joint output |
| `05_MCP2515_ODrive` | ODrive through an MCP2515 module |
| `06_StepperClosedLoop` | **no CAN**: Step/Dir stepper, AS5047 motor encoder (PID) + AS5600 joint encoder |
| `07_DCMotorPID` | **no CAN**: DC gear motor on an H-bridge, quadrature encoder, PID on the ESP32 |

## API summary
| Object | Main calls |
|---|---|
| `Encoder` | `quadrature(a, b, cpr)`, `as5047(cs)`, `as5600()`, `read()` rad, `readDegrees()`, `velocity()`, `setZero()`, `setZeroOffset()`, `reversed()`, `setSpiPins()`, `setI2cPins()` |
| `CanBus` | `CanBus(tx, rx, bitrate)` (ESP32 TWAI) or `CanBus::mcp2515(cs, bitrate, crystalHz)`; one per board |
| `ODriveMotor` | `(bus, nodeId)`, `enable()`, `disable()`, `setPosition(rad)`, `setVelocity(rad/s)`, `position()`, `state()`, `axisError()`, `online()` |
| `LocalMotor` | `stepDir(step, dir, en, stepsPerRev)`, `dcPwmDir(pwm, dir[, en, hz])`, `dcInIn(in1, in2[, hz])`, `encoder()`, `pid(kp, ki, kd)`, `feedForward()`, `integralLimit()`, `outputLimit()`, `reversed()`, `enableActiveHigh()`, `maxStepRate()` |
| `Joint` | `gearRatio()`, `reversed()`, `limitsDegrees()`, `maxVelocity()`, `maxAcceleration()`, `followingError()`, `feedback(Feedback::Joint)`, `home()` / `homeDegrees()`, `position()`, `motorSidePosition()`, `jointEncoderPosition()`, `setPositionDegrees()`, `zeroHere()` |
| `robot` | `begin(baud)`, `addJoint(name, motor[, jointEncoder])`, `addEncoder()`, `update()`, `joint(i)`, `joint("name")`, `setTelemetryRate(hz)`, `enableAll()`, `disableAll()`, `log()` |

## Protocol 2 (studio ↔ board)
- `HELLO` adds `ctl` (control kind per joint: `odrive`, `pid`, `open`, `none`) and `caps` (`gains`, `dual_enc`, `local`, `tel_ext`).
- `TEL` rows are `[pos, vel, state, err, flags, motor_side, joint_enc, target, output]` (flag 16 = ESP32-driven motor). Older studios read the first five values and keep working.
- New: `GET_GAINS` / `SET_GAINS` (live tuning, optional save to flash), `POS` with `"raw": true` (step without motion profile, used by the step test). `STATUS` adds `tdrop` (telemetry frames skipped because the link was too slow).
- 0.4.0: capability `servo`: driver type `servo` (RC servo signal, see above).
- 0.3.1: capability `calib`: `TEST_DIR {j, amt, duty}` → `DIR {menc, jenc, cmd}` when the move has ended; `SET_CAL {j, c: {gear, dir, offset, min, max, home, rev, erev, mrev, ezero}, save}`; `ZERO {j, v}` sets the current pose to `v` and answers `offset` and `ezero`.
- Telemetry at 100 Hz with 6 joints needs **921600 baud**; at 115200 use 10–20 Hz.

## Safety
- Motors are only enabled when you press Enable in the studio, or when your own code enables them.
- When motors were enabled from the studio, the board disables every motor if no message arrives for 500 ms (studio closed, cable unplugged, backend crashed).
- STOP disables every motor (no torque / driver disabled). A joint that carries a load can drop.
- ESP32-driven motors: set `followingError()` – if the joint lags the target by more than that (stall, blocked joint, wrong direction), the motor is disabled and a FAULT is reported; Clear faults before enabling again. Check the motor direction with a small move first: a reversed encoder makes the PID run away (the following-error limit catches it).
- ODrive position commands use the ODrive trapezoidal trajectory (`trap_traj` limits). Set those, plus the current and velocity limits, in odrivetool.

## ODrive / MKS ODrive Mini notes
- The library uses the CANSimple protocol of ODrive firmware 0.5.x. Don't flash newer ODrive firmware onto an MKS board.
- Each axis needs a unique node ID, set one board at a time:
  `odrv0.axis0.config.can_node_id = 1`, `odrv0.can.config.baud_rate = 500000`, `odrv0.save_configuration()`
- The MKS ODrive Mini drives one motor (axis0). Park its unused axis1 on a different free id on every board (e.g. `odrv0.axis1.config.can_node_id = 62` / `63`), or it collides with the other boards.
- Use a 3.3 V transceiver (SN65HVD230 or TJA1051T/3). Put 120 Ω termination only at the two ends of the bus.
