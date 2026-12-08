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
//   shoulder (channel 0): BIGTREETECH TMC2209 V1.3 (step/dir): STEP -> GPIO 26, DIR -> GPIO 27, EN -> GPIO 25; encoder A -> GPIO 32, B -> GPIO 33 (4000 counts per turn); joint encoder AS5600 SDA -> GPIO 21, SCL -> GPIO 22
//
// The gear ratios (shoulder: 1), the joint limits and the gains are NOT here:
// they are in the robot file and the hardware profile on the computer, and the
// app sends them to the board when it connects.

#include <RoboSim.h>

void setup() {
  robot.addJoint("shoulder", StepDir(26, 27, 25).jointEncoder(As5600()), Quadrature(32, 33, 4000));  // channel 0
  robot.begin();  // USB serial, 921600 baud
}

void loop() { robot.update(); }
