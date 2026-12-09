// DCLabRobot - ODrive motor with an extra absolute encoder on the joint output
//
// The ODrive closes its loop on its own motor encoder. The AS5600 on the joint
// output is what the studio shows as the joint position.
//
// Since library 0.3.0 the studio also receives the ODrive's own (motor side) position:
// the Motor lab's "Encoder compare" graph shows both and the gearbox backlash between them.

#include <DCLabRobot.h>

CanBus can(5, 4, 500000);
ODriveMotor shoulderMotor(can, 1);
Encoder shoulderEncoder = Encoder::as5600();   // I2C SDA 21, SCL 22 on an ESP32 DevKit

void setup() {
  robot.begin(115200);
  robot.addJoint("shoulder", shoulderMotor, shoulderEncoder).gearRatio(20);
}

void loop() {
  robot.update();

  // Your own logic can use the same objects, for example:
  // if (robot.joint("shoulder")->positionDegrees() > 80) { robot.disableAll(); }
}
