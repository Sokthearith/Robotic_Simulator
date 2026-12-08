// DCLabRobot - configure everything from the website
//
// 1. Upload this sketch once.
// 2. Open DC_LAB Robotic Studio > Hardware connection, connect to the COM port.
// 3. In "Hardware control" choose your board, CAN pins, encoders and the CAN id of
//    each joint, then press "Send to board". The ESP32 saves it and restarts.
//
// Nothing else to write. Close the Arduino Serial Monitor before connecting the studio.

#include <DCLabRobot.h>

void setup() {
  robot.begin(115200);
}

void loop() {
  robot.update();
}
