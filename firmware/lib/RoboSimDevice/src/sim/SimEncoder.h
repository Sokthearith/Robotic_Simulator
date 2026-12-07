// SimEncoder: reads a SimMotor's shaft, for tests and the PC build.
#pragma once

#include <stdint.h>

#include "../channel/IEncoder.h"
#include "../channel/Types.h"
#include "../compat.h"
#include "SimMotor.h"

namespace robosim {

/// An ideal encoder on a SimMotor: position() and velocity() are the shaft's,
/// unquantised (as in FakeDevice). readCounts() gives them in counts of `cpr`.
class SimEncoder : public IEncoder {
 public:
  explicit SimEncoder(const SimMotor& motor, int32_t cpr = 16384) : motor_(motor), cpr_(cpr) {}

  bool begin() override { return healthy_; }
  int32_t readCounts() const override {
    return static_cast<int32_t>(lround(motor_.position() * cpr_ / kTwoPi));
  }
  float position() const override { return motor_.position(); }
  float velocity() const override { return motor_.velocity(); }
  bool healthy() const override { return healthy_; }

  // --- test hooks -------------------------------------------------------------
  /// Make the encoder unhealthy (lost, magnet missing) or healthy again.
  void setHealthy(bool healthy) { healthy_ = healthy; }

 private:
  const SimMotor& motor_;
  int32_t cpr_;
  bool healthy_ = true;
};

}  // namespace robosim
