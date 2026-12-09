// CommandedEncoder: the RC servo's "encoder" (Phase 7, ADR-0026; encoder type
// "commanded"). A hobby servo has no feedback the board can read, so the
// position is the angle last commanded: where the servo should be, not a
// measurement. A joint encoder (encoder2, ADR-0025) adds a real one.
//
// `Motor` is any motor with `float angle() const`: the position (rad) it was
// last told to go to, and `bool enabled() const` (HobbyServoMotor, or a
// simulated servo: ServoMotorBase). Pure C++.
#pragma once

#include <stdint.h>

#include "../compat.h"
#include "IEncoder.h"
#include "Types.h"

namespace robosim {

template <typename Motor>
class CommandedEncoder : public IEncoder {
 public:
  /// Velocity filter time constant (s).
  static constexpr float kVelocityTauS = 0.005f;
  /// readCounts(): counts per turn, for diagnostics only.
  static constexpr float kCountsPerRev = 4096.0f;

  explicit CommandedEncoder(const Motor& motor) : motor_(motor) {}

  bool begin() override {
    was_enabled_ = motor_.enabled();
    last_ = motor_.angle();
    velocity_ = 0.0f;
    return true;
  }
  void update(float dt) override {
    const float now = motor_.angle();
    const bool enabled = motor_.enabled();
    if (enabled != was_enabled_) {
      // ENABLE's jump to the park angle (or a new one at DISABLE) is a step
      // of the command, not a speed: it must not read as an overspeed.
      was_enabled_ = enabled;
      last_ = now;
      velocity_ = 0.0f;
      return;
    }
    if (dt > 0.0f) {
      const float raw = (now - last_) / dt;
      velocity_ += dt / (kVelocityTauS + dt) * (raw - velocity_);
    }
    last_ = now;
  }
  int32_t readCounts() const override {
    return static_cast<int32_t>(lround(motor_.angle() * kCountsPerRev / kTwoPi));
  }
  float position() const override { return motor_.angle(); }
  float velocity() const override { return velocity_; }
  /// Nothing to lose: the angle is the board's own.
  bool healthy() const override { return true; }

 private:
  const Motor& motor_;
  bool was_enabled_ = false;
  float last_ = 0.0f;
  float velocity_ = 0.0f;
};

}  // namespace robosim
