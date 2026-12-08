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
//   shoulder (channel 0): BTS7960 "IBT-2" 43 A module: RPWM -> GPIO 25, LPWM -> GPIO 26 (PWM 20 kHz) (through the level shifter); encoder A -> GPIO 32, B -> GPIO 33 (1320 counts per turn)
//
// The gear ratios (shoulder: 1), the joint limits and the gains are NOT here:
// they are in the robot file and the hardware profile on the computer, and the
// app sends them to the board when it connects.

#include <RoboSim.h>

void setup() {
  robot.addJoint("shoulder", PwmHBridge::inIn(25, 26).frequency(20000), Quadrature(32, 33, 1320));  // channel 0
  robot.begin();  // USB serial, 921600 baud
}

void loop() { robot.update(); }
