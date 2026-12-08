// IController: the feedback law of one channel (HARDWARE_ABSTRACTION.md §6).
#pragma once

#include "Types.h"

namespace robosim {

class IController {
 public:
  virtual ~IController() = default;

  /// One control step: returns the motor command `u` for this tick.
  /// `target` and `measured` are positions (rad or m), `dt` in seconds.
  virtual float update(float target, float measured, float dt) = 0;
  /// Forget all history (integral, previous measurement). Called on enable and disable.
  virtual void reset() = 0;
  /// New gains from CONFIGURE_JOINT (disabled) or SET_GAINS (also while
  /// running: keep the loop's state, e.g. the integral, clamped to the new
  /// limits). A controller without gains ignores them.
  virtual void setGains(const PidGains& /*gains*/) {}
  /// |u| is clamped to this (the motor's max_output).
  virtual void setOutputLimit(float /*limit*/) {}
  /// The position frame moved by `delta` (SET_ZERO): shift any stored
  /// measurement so the change isn't seen as motion.
  virtual void shift(float /*delta*/) {}
};

}  // namespace robosim
