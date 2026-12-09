#include "DCLabPid.h"

#include <math.h>

namespace dclab {

namespace {
constexpr float kDerivativeTau = 0.003f;   // s, derivative low-pass time constant
}

void Pid::reset(float measured) {
  integral_ = 0.0f;
  previous_ = measured;
  derivative_ = 0.0f;
  output_ = 0.0f;
  saturated_ = false;
}

float Pid::update(float setpoint, float measured, float velocitySetpoint, float dt) {
  if (!(dt > 0.0f) || !isfinite(setpoint) || !isfinite(measured)) {
    return output_;
  }
  float error = setpoint - measured;

  if (isfinite(previous_)) {
    float raw = (measured - previous_) / dt;
    derivative_ += (raw - derivative_) * (dt / (dt + kDerivativeTau));
  }
  previous_ = measured;

  float unclamped = kp * error + integral_ - kd * derivative_ + kff * velocitySetpoint;
  float limit = fabsf(omax);
  // Anti-windup: integrate only when it does not push the output further into saturation
  bool pushingOut = (unclamped > limit && error > 0.0f) || (unclamped < -limit && error < 0.0f);
  if (ki != 0.0f && !pushingOut) {
    float bound = fabsf(imax);
    integral_ = constrain(integral_ + ki * error * dt, -bound, bound);
  }
  if (ki == 0.0f) {
    integral_ = 0.0f;
  }

  float out = kp * error + integral_ - kd * derivative_ + kff * velocitySetpoint;
  saturated_ = fabsf(out) > limit;
  output_ = constrain(out, -limit, limit);
  return output_;
}

}  // namespace dclab
