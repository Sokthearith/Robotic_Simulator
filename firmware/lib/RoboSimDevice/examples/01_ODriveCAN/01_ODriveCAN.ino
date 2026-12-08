// 01_ODriveCAN: one MKS ODrive Mini (ODrive firmware 0.5.x) on CAN, driven
// from the Robotic Simulator app over USB. docs/ARDUINO_API.md explains it all.
//
// Wiring (an ESP32 board, e.g. a FireBeetle 2 ESP32-E, and an MCP2515 module):
//   MCP2515 CS -> GPIO 5    SCK -> GPIO 18    SO (MISO) -> GPIO 19    SI (MOSI) -> GPIO 23
//   MCP2515 VCC -> 5 V, GND -> GND (common GND with the ODrive), INT not needed
//   MCP2515 CANH / CANL -> the ODrive's CANH / CANL; 120 ohm only at the two bus ends
//   Most MCP2515 modules run at 5 V: put a 1 k / 2 k divider on SO (MISO).
// Needs the "autowp-mcp2515" library (Library Manager: "mcp2515").
// The crystal is printed on the module's metal can: 8.000 = 8 MHz.
//
// No MCP2515? The ESP32's own CAN with a TJA1050 / MCP2562 / SN65HVD230:
//   CanBus can = CanBus::twai(5, 4, 250000);   // TX pin, RX pin, bit/s
//
// On the ODrive (odrivetool, once): axis0.config.can_node_id = 2,
// can.config.baud_rate = 250000, its own current / velocity / trap_traj
// limits no looser than the robot file's, and the two REQUIRED safety
// settings (its watchdog, startup_closed_loop_control = False):
// docs/boards/esp32-can-odrive.md. Then save_configuration().
// Put your current_lim in currentLimit() below: ENABLE is refused without it.
//
// The 1:100 gearbox, the joint limits and the gains are NOT here: they are in
// the robot file and the hardware profile (gear_ratio: 100) on the computer.

#include <RoboSim.h>

CanBus can = CanBus::mcp2515(5, 250000, 8000000);  // CS pin, bit/s, crystal (Hz)

void setup() {
  // CAN node 2 = channel 0. currentLimit: odrivetool's motor.config.current_lim (A), or lower.
  robot.addJoint("joint_1", ODrive(can, 2).currentLimit(10.0));
  robot.begin();                              // USB serial, 921600 baud
}

void loop() { robot.update(); }
