// DCLabRobot - two encoders, angles streamed to the studio automatically
//
// Wiring (ESP32 DevKit):
//   Quadrature encoder: A -> GPIO 32, B -> GPIO 33 (with 3.3 V signals)
//   AS5047 (SPI):       CS -> GPIO 5, SCK -> 18, MISO -> 19, MOSI -> 23

#include <DCLabRobot.h>

// Define encoders
Encoder joint1 = Encoder::quadrature(32, 33, 4000);   // pin A, pin B, counts per revolution (4 x lines)
Encoder joint2 = Encoder::as5047(5);                   // SPI chip-select pin

void setup() {
  robot.begin(115200);

  // Initialize
  robot.addEncoder("joint_1", joint1);
  robot.addEncoder("joint_2", joint2);
}

void loop() {
  robot.update();   // sends both angles to the website - keep loop() free of long delay()

  // Read positions for your own code
  float angle1 = joint1.readDegrees();
  float angle2 = joint2.readDegrees();
  (void)angle1;
  (void)angle2;
}
