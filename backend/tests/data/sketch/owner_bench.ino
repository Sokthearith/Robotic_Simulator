// two_link_arm_bench.ino: the board of device "bench" in a hardware profile for
// the robot "two_link_arm". Made by the Robotic Simulator's hardware setup
// (docs/HARDWARE_SETUP.md) with the simple Arduino API (docs/ARDUINO_API.md).
//
// Board: FireBeetle 2 ESP32-E (DFRobot)
// Arduino IDE: Tools > Board > ESP32 Dev Module
// Libraries:
//   RoboSimDevice (this project's firmware/lib/RoboSimDevice)
//   autowp-mcp2515 (Library Manager: "mcp2515")
//
// Wiring:
//   MCP2515 CS -> GPIO 5    SCK -> GPIO 18    SO (MISO) -> GPIO 19    SI (MOSI) -> GPIO 23
//   MCP2515 crystal: 8 MHz; CAN bus: 250 kbit/s
//   Most MCP2515 modules run at 5 V: put a 1 k / 2 k divider on SO (MISO).
//   shoulder (channel 0): ODrive axis, CAN node 2
//
// The gear ratios (shoulder: 100), the joint limits and the gains are NOT here:
// they are in the robot file and the hardware profile on the computer, and the
// app sends them to the board when it connects.

#include <RoboSim.h>

// ---------------------------------------------------------------------------
// FILL IN before you upload: each ODrive's current limit, in amps.
// Read it with odrivetool (odrv0.axis0.motor.config.current_lim) and put that
// value here, or a lower one. 0 is a placeholder, not a value: with 0 the board
// doesn't start and says "currentLimit() must be a current above 0 A".
// ---------------------------------------------------------------------------
const float SHOULDER_CURRENT_LIMIT_A = 0.0f;  // FILL IN: CAN node 2's current_lim (A)

CanBus can = CanBus::mcp2515(5, 250000, 8000000);  // CS pin, bit/s, crystal (Hz)

void setup() {
  robot.addJoint("shoulder", ODrive(can, 2).currentLimit(SHOULDER_CURRENT_LIMIT_A));  // channel 0
  robot.begin();  // USB serial, 921600 baud
}

void loop() { robot.update(); }
