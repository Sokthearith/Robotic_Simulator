// DCLabRobot - stepper driven by the ESP32 (no CAN), closed loop, two encoders
//
//   ESP32 --STEP/DIR/EN--> stepper driver (A4988 / DRV8825 / TMC2209 step mode) --> motor --> 5:1 gearbox --> joint
//   AS5047 on the MOTOR shaft (SPI)  -> the ESP32 runs the PID on it
//   AS5600 on the JOINT output (I2C) -> what the joint really does after the gearbox
//
// In the studio's Motor lab the "Encoder compare" graph shows motor side vs joint encoder:
// the difference is the backlash / belt stretch of the gearbox.
//
// Wiring (ESP32 DevKit): STEP 25, DIR 26, EN 27 | AS5047: SCK 18, MISO 19, MOSI 23, CS 15 | AS5600: SDA 21, SCL 22

#include <DCLabRobot.h>

Encoder motorEncoder = Encoder::as5047(15);   // SPI chip-select pin
Encoder jointEncoder = Encoder::as5600();     // I2C
LocalMotor arm = LocalMotor::stepDir(25, 26, 27, 3200);   // STEP, DIR, EN, 200 steps x 16 microsteps

void setup() {
  robot.begin(921600);                  // fast link: smooth graphs at 100-200 Hz

  arm.encoder(motorEncoder)             // closed loop on the motor encoder
     .pid(20, 0, 0)                     // kp in (rad/s)/rad - tune it live in the Motor lab
     .feedForward(1.0);                 // follow the motion profile speed

  robot.addJoint("arm", arm, jointEncoder)
      .gearRatio(5)                     // 5 motor turns per joint turn
      .limitsDegrees(-120, 120)
      .maxVelocity(3.0)                 // joint rad/s
      .maxAcceleration(20.0)            // joint rad/s^2
      .followingError(0.3);             // fault if the joint lags more than 0.3 rad (stall)
}

void loop() {
  robot.update();                       // runs the 1 kHz PID and talks to the studio
}
