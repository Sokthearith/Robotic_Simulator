// StepCountEncoder: the open-loop stepper's "encoder" (HARDWARE_ABSTRACTION.md
// §6, the open-loop fallback). It counts the steps the driver was sent, so
// position() is where the motor should be, not a measurement: a stalled motor
// (missed steps) goes unnoticed. Use a real encoder where that matters.
//
// `Motor` is any step generator with `int32_t stepCount()` (signed steps since
// begin) and `float stepsPerRad()` (the esp32 port's StepDirMotor). Pure C++.
#pragma once

#include <stdint.h>

#include "../channel/IEncoder.h"
#include "../compat.h"

namespace robosim {
namespace easy {

template <typename Motor>
class StepCountEncoder : public IEncoder {
 public:
  /// Velocity filter time constant (s).
  static constexpr float kVelocityTauS = 0.005f;

  explicit StepCountEncoder(const Motor& motor) : motor_(motor) {}

  bool begin() override {
    last_ = motor_.stepCount();
    velocity_ = 0.0f;
    return true;
  }
  void update(float dt) override {
    const int32_t now = motor_.stepCount();
    // Unsigned subtraction: a count that wrapped still gives the right step.
    const int32_t delta =
        static_cast<int32_t>(static_cast<uint32_t>(now) - static_cast<uint32_t>(last_));
    last_ = now;
    const float per_rad = motor_.stepsPerRad();
    if (dt <= 0.0f || per_rad <= 0.0f) {
      return;
    }
    const float raw = static_cast<float>(delta) / per_rad / dt;
    const float alpha = dt / (kVelocityTauS + dt);
    velocity_ += alpha * (raw - velocity_);
  }
  int32_t readCounts() const override { return motor_.stepCount(); }
  float position() const override {
    const float per_rad = motor_.stepsPerRad();
    return per_rad > 0.0f ? static_cast<float>(motor_.stepCount()) / per_rad : 0.0f;
  }
  float velocity() const override { return velocity_; }
  /// Nothing to lose: the count is the driver's own.
  bool healthy() const override { return true; }

 private:
  const Motor& motor_;
  int32_t last_ = 0;
  float velocity_ = 0.0f;
};

}  // namespace easy
}  // namespace robosim
