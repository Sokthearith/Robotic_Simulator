// DCLabRobot 0.4 - an RC servo driven straight from an ESP32 pin ("direct" architecture).
//
// Wiring (see Hardware control > Joint hardware & wiring in DC_LAB Robotic Studio):
//   servo signal (orange / yellow) -> GPIO 18
//   servo V+ (red)                 -> separate 5-6 V supply rated for the servo's stall current
//   servo GND (brown / black)      -> supply GND AND ESP32 GND (common ground)
// Never power the servo from the ESP32 3V3 / 5V pins.

#include <DCLabRobot.h>

LocalMotor pan = LocalMotor::servo(18, 1000, 2000, PI / 2);   // signal pin, pulse min / max (us), travel (rad)

void setup() {
  robot.begin(115200);
  robot.addJoint("pan", pan).limitsDegrees(-45, 45);
}

void loop() {
  robot.update();
}
