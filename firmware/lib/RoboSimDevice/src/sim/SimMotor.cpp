#include "SimMotor.h"

#include <cmath>

namespace robosim {

void SimMotor::enable() {
  enabled_ = true;
  u_ = 0.0f;
}

void SimMotor::disable() {
  enabled_ = false;
  u_ = 0.0f;
}

void SimMotor::setOutput(float u) {
  if (!enabled_ || std::isnan(u)) {
    u_ = 0.0f;
    return;
  }
  u_ = u > max_output_ ? max_output_ : (u < -max_output_ ? -max_output_ : u);
}

MotorCapabilities SimMotor::capabilities() const {
  MotorCapabilities caps;
  caps.max_output = max_output_;
  caps.velocity_output = true;
  caps.current_sense = false;
  return caps;
}

float SimMotor::current() const {
  if (!enabled_) {
    return 0.0f;
  }
  return 0.3f + 0.2f * std::fabs(vel_) / max_output_;
}

void SimMotor::step(float dt) {
  if (!(dt > 0.0f)) {
    return;
  }
  if (!std::isnan(runaway_)) {
    vel_ = runaway_;
  } else if (enabled_ && !blocked_) {
    vel_ = u_;
  } else {
    vel_ = 0.0f;
  }
  pos_ += vel_ * dt;
}

}  // namespace robosim
