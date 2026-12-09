// DCLabRobot - ESP32 + 2x MKS ODrive Mini on one CAN bus (2 joints)
//
//   Laptop --USB-C--> ESP32 --GPIO5/4--> CAN transceiver --CANH/CANL--> ODrive A --> ODrive B
//
// The MKS ODrive Mini drives ONE motor (axis0). Its firmware (0.5.1) still has an unused
// axis1 that also talks on CAN, so park it on a free id. Once per board in odrivetool:
//   board A: odrv0.axis0.config.can_node_id = 0   odrv0.axis1.config.can_node_id = 62
//   board B: odrv0.axis0.config.can_node_id = 1   odrv0.axis1.config.can_node_id = 63
//   odrv0.can.config.baud_rate = 500000            (default is 250000)
//   odrv0.save_configuration()
// 120 ohm termination only at the two ends of the bus (transceiver module + last ODrive).

#include <DCLabRobot.h>

CanBus can(5, 4, 500000);   // ESP32 TX pin, RX pin, bit/s

ODriveMotor boardA(can, 0);
ODriveMotor boardB(can, 1);

void setup() {
  robot.begin(115200);

  robot.addJoint("base", boardA).gearRatio(10);
  robot.addJoint("shoulder", boardB).gearRatio(10).limitsDegrees(-90, 90);
}

void loop() {
  robot.update();   // positions to the studio, Enable / move / STOP from the studio
}
