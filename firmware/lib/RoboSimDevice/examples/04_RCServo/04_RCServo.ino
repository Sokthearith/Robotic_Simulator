// 04_RCServo: an RC (hobby) servo as a joint, driven from the Robotic
// Simulator app over USB. docs/ARDUINO_API.md explains it all.
//
//   "gripper":  an RC servo (SG90, MG996R...) on one signal pin. It runs its
//               own position loop; the board sends the angle as a 50 Hz pulse
//               and reports the angle it commanded (it can't measure it).
//
// Wiring (an ESP32 DevKit; any free output pin will do):
//   servo signal (orange/yellow) -> GPIO 13
//   servo + (red)                -> a separate 5-6 V supply, NOT the board's 5V/3V3 pin
//   servo - (brown/black)        -> that supply's minus AND the board's GND
// A servo draws amps when it stalls: powered from the board it resets the
// board, or worse.
//
// Servo(pin, min_us, max_us, range_deg): the pulse at one end, at the other
// end, and the degrees of travel between them (check the servo's data
// sheet; 500-2500 us over 180 degrees is common). Angle 0 is the middle.
// The servo gets no pulses until the app enables it (it is limp), then it
// jumps to its park angle (0 here, or .park(degrees)): keep clear.

#include <RoboSim.h>

void setup() {
  robot.addJoint("gripper", Servo(13, 500, 2500, 180));
  robot.begin();  // USB serial, 921600 baud
}

void loop() {
  robot.update();  // keep loop() fast: no delay()

  // Your own code can read it, e.g. robot.joint("gripper").positionDegrees()
  // (the angle commanded, from the middle).
}
