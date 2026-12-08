// two_link_arm_arm.ino: the board of device "arm" in a hardware profile for the
// robot "two_link_arm". Made by the Robotic Simulator's hardware setup
// (docs/HARDWARE_SETUP.md) with the simple Arduino API (docs/ARDUINO_API.md).
//
// Board: ESP32 DevKit (ESP32-WROOM-32)
// Arduino IDE: Tools > Board > ESP32 Dev Module
// Libraries:
//   RoboSimDevice (this project's firmware/lib/RoboSimDevice)
//
// Wiring:
//   shoulder (channel 0): TowerPro SG90 micro servo: servo signal -> GPIO 13 (500 to 2400 µs = 180°); power it from its own supply
//
// The gear ratios (shoulder: 1), the joint limits and the gains are NOT here:
// they are in the robot file and the hardware profile on the computer, and the
// app sends them to the board when it connects.

#include <RoboSim.h>

void setup() {
  robot.addJoint("shoulder", Servo(13, 500, 2400, 180));  // channel 0
  robot.begin();  // USB serial, 921600 baud
}

void loop() { robot.update(); }
