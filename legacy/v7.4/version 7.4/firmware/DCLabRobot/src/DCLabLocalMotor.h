// LocalMotor: a motor driven straight from ESP32 pins, with the control loop on
// the ESP32. Use it when there is no CAN motor driver: the microcontroller reads
// the encoder itself and runs the PID.
//
//   Step/Dir stepper driver (A4988, DRV8825, TMC2209 in step mode, closed-loop drivers...):
//     LocalMotor base = LocalMotor::stepDir(25, 26, 27, 3200);   // STEP, DIR, EN (-1 = none), steps per motor turn (200 x 16)
//
//   DC motor on an H-bridge:
//     LocalMotor arm  = LocalMotor::dcPwmDir(32, 33);            // PWM pin, DIR pin  (e.g. MD10C, Cytron, DRV8871 in PH/EN)
//     LocalMotor arm2 = LocalMotor::dcInIn(32, 33);              // IN1, IN2          (e.g. L298N, DRV8833, TB6612 IN pins)
//
//   RC servo (v0.4): a motor MODULE with its own driver and position loop. The ESP32 only sends
//   the 50 Hz pulse; power the servo from its own 5-6 V supply (never from the ESP32 pins).
//     LocalMotor pan = LocalMotor::servo(18, 1000, 2000, PI / 2);   // signal pin, pulse min / max (us), travel (rad)
//
//   Encoder on the MOTOR shaft closes the loop (PID). Without one, a stepper runs open loop.
//     Encoder motorEnc = Encoder::quadrature(34, 35, 2400);
//     base.encoder(motorEnc).pid(20, 0, 0);
//
// Units: radians at the motor shaft. Gains:
//   stepper: output = motor speed in rad/s   -> kp in (rad/s)/rad, kff = 1 is a good start
//   DC motor: output = PWM duty -1..1         -> kp in duty/rad
//
// The control loop runs at 1 kHz from robot.update(): keep loop() free of long delay() calls.
#pragma once

#include <Arduino.h>

#include "DCLabActuator.h"
#include "DCLabEncoder.h"
#include "DCLabPid.h"

namespace dclab {

constexpr int kMaxLocalMotors = 4;   // each one owns an LEDC timer (step frequency / PWM)

class LocalMotor : public Actuator {
 public:
  enum class Kind : uint8_t {
    StepDir,
    DcPwmDir,
    DcInIn,
    Servo,      // RC servo: 50 Hz pulse on one pin, position loop inside the servo (open loop here)
  };

  LocalMotor() = default;

  static LocalMotor stepDir(int stepPin, int dirPin, int enablePin, float stepsPerRev);
  static LocalMotor dcPwmDir(int pwmPin, int dirPin, int enablePin = -1, uint32_t pwmHz = 20000);
  static LocalMotor dcInIn(int in1Pin, int in2Pin, uint32_t pwmHz = 20000);
  // pulse minUs..maxUs spans `travelRad`, centred on 0 rad (e.g. 1000..2000 us = +-45 deg for PI/2)
  static LocalMotor servo(int signalPin, uint16_t minUs = 1000, uint16_t maxUs = 2000, float travelRad = 1.5707963f);

  // Setup (call in setup(), before the first robot.update())
  LocalMotor& encoder(Encoder& motorEncoder);       // encoder on the motor shaft -> closed loop
  LocalMotor& pid(float kp, float ki, float kd);
  LocalMotor& feedForward(float kff);               // stepper: 1.0 = follow the profile speed
  LocalMotor& integralLimit(float imax);
  LocalMotor& outputLimit(float omax);              // DC: max duty 0..1, stepper: max rad/s
  LocalMotor& motion(float maxVelocity, float maxAcceleration);   // motor rad/s, rad/s^2
  LocalMotor& followingError(float motorRad);       // fault when the error exceeds this (0 = off)
  LocalMotor& reversed(bool on = true);             // flip the motor direction
  LocalMotor& enableActiveHigh(bool on = true);     // stepper EN pin polarity (default: active LOW)
  LocalMotor& maxStepRate(float stepsPerSecond);    // stepper only, default 20000

  // Actuator
  bool begin() override;
  void enable() override;
  void disable() override;
  void setPosition(float motorRad) override;
  void setVelocity(float motorRadPerSec) override;
  void setPositionStep(float motorRad) override;
  void clearErrors() override;
  float position() const override;
  float velocity() const override;
  bool hasFeedback() const override { return started_; }
  bool online() const override;
  bool enabled() const override { return enabled_; }
  uint8_t state() const override { return started_ ? (enabled_ ? 8 : 1) : 0; }
  uint32_t axisError() const override { return faultBits_; }
  ControlKind controlKind() const override;
  void service(uint32_t nowUs) override;
  void setMotionLimits(float maxVelocity, float maxAcceleration, float followingError) override;
  bool setGains(JsonObjectConst gains, String& error) override;
  void writeGains(JsonObject out) const override;
  float target() const override { return enabled_ ? setpoint_ : NAN; }
  float output() const override { return output_; }
  const char* faultCode() const override;
  const char* faultText() const override { return faultText_; }
  void setExternalFeedback(float motorRad) override { external_ = motorRad; }
  bool acceptsExternalFeedback() const override { return true; }
  void holdHere() override;

  // Calibration: a short open-loop move while the motor is disabled, to check that the motor
  // and its encoder agree on the direction. travel = motor rad (stepper: moved at 2 rad/s;
  // DC motor: driven at `duty` until its feedback moved `travel`, at most 0.6 s).
  bool startDirectionTest(float travel, float duty, String& error);
  bool directionTestRunning() const { return testState_ == TestState::Running; }
  bool takeDirectionTestResult(float& encoderDelta, float& commanded);   // true once, when finished

  // Info
  Kind kind() const { return kind_; }
  const char* kindName() const;
  bool closedLoop() const { return encoder_ != nullptr || isfinite(external_); }
  Encoder* motorEncoder() const { return encoder_; }
  int pin(int index) const { return pins_[index]; }   // stepdir: step, dir, en; pwm/dir: pwm, dir, en; in/in: in1, in2; servo: signal
  uint16_t servoMinUs() const { return servoMinUs_; }
  uint16_t servoMaxUs() const { return servoMaxUs_; }
  float servoTravel() const { return servoTravel_; }
  float stepsPerRev() const { return stepsPerRev_; }
  uint32_t pwmHz() const { return pwmHz_; }
  bool isReversed() const { return reversed_; }
  bool enableIsActiveHigh() const { return enableActiveHigh_; }
  const char* lastError() const { return error_; }
  const Pid& pidState() const { return pid_; }

 private:
  float measured() const;
  void advanceSetpoint(float dt);
  void applyOutput(float out, float dt);
  void setStepRate(float stepsPerSecond);
  void setDuty(float duty);
  void writeServo(float motorRad);   // servo pulse for a position (0 = pulses off when not enabled)
  void writeEnablePin(bool on);
  void latchFault(uint8_t bit, const char* text);
  void serviceDirectionTest(uint32_t nowUs);
  void finishDirectionTest();
  void outputsOff();

  Kind kind_ = Kind::StepDir;
  int pins_[3] = {-1, -1, -1};
  int channel_ = -1;
  float stepsPerRev_ = 200.0f;
  uint32_t pwmHz_ = 20000;
  uint16_t servoMinUs_ = 1000;
  uint16_t servoMaxUs_ = 2000;
  float servoTravel_ = 1.5707963f;
  float maxStepRate_ = 20000.0f;
  bool reversed_ = false;
  bool enableActiveHigh_ = false;

  Encoder* encoder_ = nullptr;
  Pid pid_;
  bool gainsSet_ = false;

  bool started_ = false;
  bool enabled_ = false;
  const char* error_ = "not started";

  enum class Mode : uint8_t { Position, Velocity };
  Mode mode_ = Mode::Position;
  float goal_ = 0.0f;          // motor rad (position mode)
  float goalVelocity_ = 0.0f;  // motor rad/s (velocity mode)
  float setpoint_ = 0.0f;      // profiled setpoint
  float setpointVelocity_ = 0.0f;
  float maxVelocity_ = 20.0f;
  float maxAcceleration_ = 200.0f;
  float followingError_ = 0.0f;
  uint32_t followingSinceUs_ = 0;

  float external_ = NAN;
  float stepCount_ = 0.0f;     // open-loop position (steps)
  float appliedRate_ = 0.0f;   // steps/s currently on the STEP pin
  float output_ = 0.0f;
  uint32_t lastServiceUs_ = 0;

  uint8_t faultBits_ = 0;
  const char* faultText_ = "";

  enum class TestState : uint8_t { Idle, Running, Done };
  TestState testState_ = TestState::Idle;
  uint32_t testStartUs_ = 0;
  uint32_t testDurationUs_ = 0;
  float testStart_ = 0.0f;
  float testEncoderStart_ = NAN;
  float testTravel_ = 0.5f;
  float testCommand_ = 0.0f;
  float testResult_ = NAN;
};

}  // namespace dclab
