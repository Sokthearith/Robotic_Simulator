// PidController: PID with anti-windup and derivative on measurement.
#pragma once

#include "../compat.h"

#include "IController.h"
#include "Types.h"

namespace robosim {

/// u = kp·e + I + D, clamped to ±output_limit, with e = target − measured.
///
/// - **Anti-windup:** the integral term I is clamped to ±i_max, and it doesn't
///   integrate while the output is saturated in the direction the error pushes
///   (conditional integration).
/// - **Derivative on measurement:** D = −kd · d(measured)/dt, so a step in the
///   target gives no derivative kick. The first update after reset() has D = 0.
class PidController : public IController {
 public:
  PidController() = default;
  explicit PidController(const PidGains& gains, float output_limit = INFINITY)
      : gains_(gains), out_limit_(output_limit) {}

  float update(float target, float measured, float dt) override;
  void reset() override;
  /// New gains, also while running (SET_GAINS): the integral term is kept,
  /// clamped to the new i_max, so the output doesn't jump from windup.
  void setGains(const PidGains& gains) override;
  void setOutputLimit(float limit) override { out_limit_ = limit; }
  void shift(float delta) override { prev_measured_ += delta; }

  const PidGains& gains() const { return gains_; }
  float outputLimit() const { return out_limit_; }
  /// The terms of the last update, for tests and tuning.
  float pTerm() const { return p_; }
  float iTerm() const { return i_; }
  float dTerm() const { return d_; }
  float output() const { return u_; }
  bool saturated() const { return saturated_; }

 private:
  PidGains gains_{};
  float out_limit_ = INFINITY;
  float i_ = 0.0f;
  float p_ = 0.0f;
  float d_ = 0.0f;
  float u_ = 0.0f;
  float prev_measured_ = 0.0f;
  bool has_prev_ = false;
  bool saturated_ = false;
};

}  // namespace robosim
