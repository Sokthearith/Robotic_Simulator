#include "PidController.h"

namespace robosim {

namespace {
float clampAbs(float x, float limit) { return x > limit ? limit : (x < -limit ? -limit : x); }
}  // namespace

float PidController::update(float target, float measured, float dt) {
  if (!(dt > 0.0f)) {
    return u_;
  }
  const float e = target - measured;
  p_ = gains_.kp * e;
  d_ = has_prev_ ? -gains_.kd * (measured - prev_measured_) / dt : 0.0f;
  prev_measured_ = measured;
  has_prev_ = true;

  // Conditional integration: hold the integral while the output (with the old
  // integral) is already saturated in the direction this error would push it.
  const float before = p_ + i_ + d_;
  const bool push_up = before >= out_limit_ && e > 0.0f;
  const bool push_down = before <= -out_limit_ && e < 0.0f;
  if (!push_up && !push_down) {
    i_ = clampAbs(i_ + gains_.ki * e * dt, gains_.i_max);
  } else {
    i_ = clampAbs(i_, gains_.i_max);  // i_max may have shrunk
  }

  const float raw = p_ + i_ + d_;
  u_ = clampAbs(raw, out_limit_);
  saturated_ = u_ != raw;
  return u_;
}

void PidController::setGains(const PidGains& gains) {
  gains_ = gains;
  i_ = clampAbs(i_, gains_.i_max);
}

void PidController::reset() {
  i_ = p_ = d_ = u_ = 0.0f;
  prev_measured_ = 0.0f;
  has_prev_ = false;
  saturated_ = false;
}

}  // namespace robosim
