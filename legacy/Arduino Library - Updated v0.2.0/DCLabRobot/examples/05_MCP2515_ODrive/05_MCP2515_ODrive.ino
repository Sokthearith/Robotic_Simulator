// DCLabRobot - ESP32 + MCP2515 SPI CAN module (MCP2515 + TJA1050 board) + MKS ODrive Mini
//
// Wiring (ESP32 DevKit / FireBeetle 2 ESP32-E, default SPI pins):
//   MCP2515 CS  -> GPIO 5      MCP2515 SCK -> GPIO 18
//   MCP2515 SO  -> GPIO 19     MCP2515 SI  -> GPIO 23
//   MCP2515 VCC -> 5V          MCP2515 GND -> GND        (INT is not needed)
//   MCP2515 CANH/CANL -> ODrive CANH/CANL, common GND with the ODrive
// The crystal is printed on the module's metal can: 8.000 = 8 MHz.
// Needs the libraries ArduinoJson (7.x) and autowp-mcp2515.

#include <DCLabRobot.h>

CanBus can = CanBus::mcp2515(5, 250000, 8000000);   // CS pin, bit/s (ODrive default 250k), crystal Hz
ODriveMotor jointMotor(can, 2);                       // ODrive axis0 CAN node id

void setup() {
  robot.begin(115200);
  Encoder::setSpiPins(18, 19, 23);                    // SCK, MISO, MOSI
  robot.addJoint("joint_1", jointMotor).gearRatio(100);   // 1:100 gearbox -> output angle in the studio
}

void loop() {
  robot.update();   // streams the joint angle to the studio, runs its commands
}
