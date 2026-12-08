// 02_StepDir: two stepper motors on step/dir drivers (A4988, DRV8825, TMC2209
// in step/dir mode), driven from the Robotic Simulator app over USB.
// docs/ARDUINO_API.md explains it all.
//
//   "base":      no encoder: open loop, its position is the steps it was sent
//   "shoulder":  an A/B encoder on the motor shaft: closed loop, measured
//
// Wiring (an ESP32 DevKit; any free output pins will do):
//   base:      STEP -> GPIO 26, DIR -> GPIO 27, EN -> GPIO 25
//   shoulder:  STEP -> GPIO 16, DIR -> GPIO 17, EN -> GPIO 4
//              encoder A -> GPIO 32, B -> GPIO 33 (1000 lines = 4000 counts per turn)
// Put a pull-up (or pull-down, by the driver's EN level) on each EN pin, so
// the drivers stay off while the board boots.
//
// Steps per turn and microsteps are defaults here (200 and 16): the hardware
// profile on the computer sends the real ones, with the gear ratio and limits.

#include <RoboSim.h>

void setup() {
  robot.addJoint("base", StepDir(26, 27, 25));
  robot.addJoint("shoulder", StepDir(16, 17, 4), Quadrature(32, 33, 4000));
  robot.begin();  // USB serial, 921600 baud
}

void loop() {
  robot.update();  // keep loop() fast: no delay()

  // Your own code can read the joints, e.g. robot.joint("shoulder").position()
  // (radians at the motor shaft).
}
