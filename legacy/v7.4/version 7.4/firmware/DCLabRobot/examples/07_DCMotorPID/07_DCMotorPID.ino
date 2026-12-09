// DCLabRobot - DC gear motor on an H-bridge, PID on the ESP32 (no CAN)
//
//   ESP32 --PWM/DIR--> H-bridge (Cytron MD10C, DRV8871, BTS7960 ...) --> DC motor with encoder --> 30:1 gearbox
//   Quadrature encoder on the motor shaft, read by the ESP32 with interrupts.
//
// For an IN1/IN2 bridge (L298N, DRV8833, TB6612) use LocalMotor::dcInIn(in1, in2) instead.
// Tune kp / ki / kd live in the studio's Motor lab, then copy the values back here.
//
// Wiring (ESP32 DevKit): PWM 32, DIR 33 | encoder A 34, B 35 (add 10k pull-ups to 3.3 V: GPIO 34-39 have none)

#include <DCLabRobot.h>

Encoder motorEncoder = Encoder::quadrature(34, 35, 1200);   // A, B, counts/rev = 4 x 300 lines
LocalMotor wrist = LocalMotor::dcPwmDir(32, 33);             // PWM pin, DIR pin (20 kHz)

void setup() {
  robot.begin(921600);

  wrist.encoder(motorEncoder)
       .pid(0.5, 0.8, 0.01)          // kp in duty/rad at the motor
       .integralLimit(0.4)           // anti-windup: integral term at most 40 % duty
       .outputLimit(0.9);            // never more than 90 % duty

  robot.addJoint("wrist", wrist)
      .gearRatio(30)
      .limitsDegrees(-170, 170)
      .maxVelocity(4.0)
      .maxAcceleration(30.0)
      .followingError(0.5);
}

void loop() {
  robot.update();
}
