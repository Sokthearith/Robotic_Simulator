# DCLabRobot – Arduino library for DC_LAB Robotic Studio

Lets an ESP32, ESP32-S3 or ESP32-C3 talk to the studio over USB-C. It reads encoders, drives ODrive / MKS ODrive Mini axes over CAN, and streams every joint to the website.

## Install
1. In Arduino IDE: **Library Manager** → install **ArduinoJson** (version 7) and **autowp-mcp2515**.
2. Get this library in one of these ways:
   - in the studio: **Hardware connection → Hardware control → Arduino library (.zip)**, then **Sketch → Include Library → Add .ZIP Library**, or
   - copy the `DCLabRobot` folder into `Documents\Arduino\libraries`.
3. In **Tools → Board**, select an ESP32 board.

## Option A – configure it on the website (2 lines of code)
```cpp
#include <DCLabRobot.h>
void setup() { robot.begin(115200); }
void loop()  { robot.update(); }
```
Upload once. In the studio, set the microcontroller, pins, encoders and the CAN ID of each joint, then press **Send to board**. The board checks the configuration, saves it in flash and restarts.

## Option B – declare the hardware in code
```cpp
#include <DCLabRobot.h>

CanBus can(5, 4, 500000);                            // TX pin, RX pin, bit/s
ODriveMotor base(can, 0);                            // CAN node id 0
Encoder joint1 = Encoder::quadrature(32, 33, 4000);  // A, B, counts/rev (4 x lines)
Encoder joint2 = Encoder::as5047(15);                // SPI CS pin
Encoder joint3 = Encoder::as5600();                  // I2C

void setup() {
  robot.begin(115200);
  robot.addJoint("base", base).gearRatio(10).limitsDegrees(-90, 90);
  robot.addEncoder("joint_1", joint1);
  robot.addEncoder("joint_2", joint2);
}

void loop() {
  robot.update();                       // sends positions to the studio automatically
  float angle1 = joint1.readDegrees();  // use them in your own code too
}
```
The studio's **Generate Arduino sketch** button writes this code for you.

## CAN hardware: built-in CAN or an MCP2515 module
| Hardware | Code | Pins |
|---|---|---|
| ESP32 built-in CAN (TWAI) + transceiver (SN65HVD230, TJA1051T/3, MCP2562, ...) | `CanBus can(5, 4, 500000);` | TX, RX |
| MCP2515 SPI module (blue MCP2515 + TJA1050 board) | `CanBus can = CanBus::mcp2515(5, 250000, 8000000);` | CS + SPI (SCK/MISO/MOSI via `Encoder::setSpiPins`) |

- **MCP2515 crystal:** the third number is the crystal printed on the module (8.000 = 8 MHz, 16.000 = 16 MHz). A wrong value makes the bit rate wrong, and nothing is received.
- **MCP2515 library:** the MCP2515 path uses the **autowp-mcp2515** library (Library Manager: search "mcp2515", by autowp).
- **5 V MISO:** most MCP2515 boards run at 5 V, so their SO (MISO) line outputs 5 V, while the ESP32 is rated for 3.3 V. A 1 kΩ / 2 kΩ divider on MISO is the safe fix.
- **Example:** `05_MCP2515_ODrive`.

## API summary
| Object | Main calls |
|---|---|
| `Encoder` | `quadrature(a, b, cpr)`, `as5047(cs)`, `as5600()`, `read()` rad, `readDegrees()`, `velocity()`, `setZero()`, `reversed()`, `setSpiPins()`, `setI2cPins()` |
| `CanBus` | `CanBus(tx, rx, bitrate)` (ESP32 TWAI) or `CanBus::mcp2515(cs, bitrate, crystalHz)`; one per board |
| `ODriveMotor` | `(bus, nodeId)`, `enable()`, `disable()`, `setPosition(rad)`, `setVelocity(rad/s)`, `position()`, `state()`, `axisError()`, `online()` |
| `Joint` | `gearRatio()`, `reversed()`, `limitsDegrees()`, `maxVelocity()`, `position()`, `setPositionDegrees()`, `zeroHere()` |
| `robot` | `begin(baud)`, `addJoint()`, `addEncoder()`, `update()`, `joint(i)`, `joint("name")`, `setTelemetryRate(hz)`, `enableAll()`, `disableAll()`, `log()` |

## Safety
- Motors are only enabled when you press Enable in the studio, or when your own code enables them.
- When motors were enabled from the studio, the board puts every axis in IDLE if no message arrives for 500 ms. That happens if you close the studio, unplug the cable or the backend crashes.
- STOP also sets IDLE, which means no torque. A joint that carries a load can drop.
- Position commands use the ODrive trapezoidal trajectory (`trap_traj` limits). Velocity commands use `vel_ramp_rate`. Set those limits, plus the current and velocity limits, in odrivetool.

## ODrive / MKS ODrive Mini notes
- The library uses the CANSimple protocol of ODrive firmware 0.5.x. Don't flash newer ODrive firmware onto an MKS board.
- Each axis needs a unique node ID, set one board at a time:
  `odrv0.axis0.config.can_node_id = 1`, `odrv0.can.config.baud_rate = 500000`, `odrv0.save_configuration()`
- The MKS ODrive Mini drives one motor (axis0). Park its unused axis1 on a different free id on every board (e.g. `odrv0.axis1.config.can_node_id = 62` / `63`), or it collides with the other boards.
- Use a 3.3 V transceiver (SN65HVD230 or TJA1051T/3). Put 120 Ω termination only at the two ends of the bus.
