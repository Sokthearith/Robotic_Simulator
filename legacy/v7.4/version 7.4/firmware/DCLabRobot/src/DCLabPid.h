// PID position controller used by LocalMotor.
//
//   out = kp*e + ki*integral(e) - kd*d(measured)/dt + kff*velocitySetpoint
//
// - Derivative on the measurement (no kick when the target jumps), low-pass filtered.
// - Integral clamped to +/- imax and frozen while the output is saturated (anti-windup).
// - Output clamped to +/- omax.
#pragma once

#include <Arduino.h>

namespace dclab {

class Pid {
 public:
  float kp = 0.0f;
  float ki = 0.0f;
  float kd = 0.0f;
  float kff = 0.0f;
  float imax = 1.0e9f;
  float omax = 1.0e9f;

  void reset(float measured);
  float update(float setpoint, float measured, float velocitySetpoint, float dt);

  float integral() const { return integral_; }
  float lastOutput() const { return output_; }
  bool saturated() const { return saturated_; }

 private:
  float integral_ = 0.0f;
  float previous_ = NAN;
  float derivative_ = 0.0f;
  float output_ = 0.0f;
  bool saturated_ = false;
};

}  // namespace dclab
