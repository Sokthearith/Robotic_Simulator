// ServoMotorBase: the shared part of an RC (hobby) servo driver (Phase 7,
// ADR-0026; motor type "rc_servo"). Pure C++: a board driver only says how
// to send a pulse width (writePulse) and how to stop the pulses (stopPulses).
//
// A servo closes its own position loop: the board sends a pulse every 20 ms
// whose width is the angle. So setOutput(u) takes a position, not an effort
// (MotorCapabilities::position_output): angle 0 is the middle pulse,
// ±range/2 the min_us and max_us pulses:
//
//     pulse = (min_us + max_us) / 2 + angle / (range / 2) × (max_us − min_us) / 2
//
// The angle is clamped to ±range/2. The Channel drives it through a
// PassThroughController, so it gets the trajectory's smooth setpoint.
//
// Safety:
// - no pulses at all while disabled: most servos then go limp; enable() starts
//   them at the park angle (the servo jumps there: SAFETY.md, ADR-0026);
// - the settings (CONFIGURE_JOINT's "motor": min_us, max_us, range, park)
//   change only while disabled, and a park outside ±range/2 is refused.
// The servo's power must come from its own supply, never from the board.
#pragma once

#include <stdint.h>

#include "../compat.h"
#include "IMotor.h"
#include "Types.h"

namespace robosim {

/// A servo's pulse range and travel. Angles in rad (channel units).
struct ServoSettings {
  uint16_t min_us = 1000;  ///< the pulse at -range/2
  uint16_t max_us = 2000;  ///< the pulse at +range/2
  float range = kTwoPi / 4.0f;  ///< the travel between them (rad): 90° by default
  float park = 0.0f;            ///< where enable() puts it (rad, within ±range/2)
};

class ServoMotorBase : public IMotor {
 public:
  /// The shortest and longest pulse accepted (µs), and the widest travel.
  static constexpr uint16_t kMinPulseUs = 400;
  static constexpr uint16_t kMaxPulseUs = 2600;
  static constexpr float kMaxRange = 2.0f * kTwoPi;

  explicit ServoMotorBase(const ServoSettings& settings) : s_(settings), angle_(settings.park) {}

  /// The rules setSettings() checks: min < max, both within the accepted
  /// pulses, 0 < range <= kMaxRange, |park| <= range/2.
  static bool valid(const ServoSettings& s) {
    return s.min_us >= kMinPulseUs && s.max_us <= kMaxPulseUs && s.min_us < s.max_us &&
           isfinite(s.range) && s.range > 0.0f && s.range <= kMaxRange && isfinite(s.park) &&
           fabs(s.park) <= s.range * 0.5f;
  }
  /// New settings (CONFIGURE_JOINT). false (nothing changes): enabled, or
  /// not valid(). The angle read back becomes the park angle.
  bool setSettings(const ServoSettings& s) {
    if (enabled_ || !valid(s)) {
      return false;
    }
    s_ = s;
    angle_ = s.park;
    return true;
  }
  const ServoSettings& settings() const { return s_; }

  /// The angle last commanded (rad): CommandedEncoder reads it.
  float angle() const { return angle_; }
  /// The pulse being sent (µs); 0 while disabled (no pulses).
  uint16_t pulseUs() const { return enabled_ ? pulseFor(angle_) : 0; }
  /// The pulse width for `angle` (clamped to the travel).
  uint16_t pulseFor(float angle) const {
    const float half = s_.range * 0.5f;
    const float a = angle > half ? half : (angle < -half ? -half : angle);
    const float mid = 0.5f * (static_cast<float>(s_.min_us) + static_cast<float>(s_.max_us));
    const float span = 0.5f * (static_cast<float>(s_.max_us) - static_cast<float>(s_.min_us));
    return static_cast<uint16_t>(lround(mid + a / half * span));
  }

  // IMotor
  /// Start the pulses at the park angle. Nothing if the hardware didn't start.
  void enable() override {
    if (!ready_) {
      return;
    }
    angle_ = s_.park;
    enabled_ = true;
    writePulse(pulseFor(angle_));
  }
  /// Stop the pulses at once (the servo goes limp; the angle read back stays).
  void disable() override {
    enabled_ = false;
    stopPulses();
  }
  bool enabled() const override { return enabled_; }
  /// Go to angle `u` (rad), clamped to ±range/2. Ignored while disabled or
  /// for a non-finite `u`.
  void setOutput(float u) override {
    if (!enabled_ || !isfinite(u)) {
      return;
    }
    const float half = s_.range * 0.5f;
    angle_ = u > half ? half : (u < -half ? -half : u);
    writePulse(pulseFor(angle_));
  }
  MotorCapabilities capabilities() const override {
    MotorCapabilities c;
    c.max_output = s_.range * 0.5f;
    c.position_output = true;
    return c;
  }

 protected:
  /// Send pulses of `us` µs from now on.
  virtual void writePulse(uint16_t us) = 0;
  /// Send no pulses (the output stays low).
  virtual void stopPulses() = 0;
  /// The driver's begin() says whether the hardware works.
  void setReady(bool ready) { ready_ = ready; }

 private:
  ServoSettings s_;
  float angle_;
  bool enabled_ = false;
  bool ready_ = false;
};

}  // namespace robosim
