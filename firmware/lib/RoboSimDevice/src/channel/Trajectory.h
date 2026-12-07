// Trajectory: the trapezoidal setpoint generator of one channel.
#pragma once

#include <stdint.h>

#include "../compat.h"

namespace robosim {

enum class TrajectoryMode : uint8_t {
  Hold,      ///< the setpoint stands still
  Position,  ///< heading for target(), at most min(vel limit, vel cap), at most acc
  Velocity,  ///< running at targetVelocity(), ramping at acc
  Decel,     ///< ramping down to 0 at acc; becomes Hold when stopped
};

/// A velocity- and acceleration-limited setpoint, stepped at a fixed dt.
///
/// The algorithm of FakeDevice's SimChannel.step(): in position mode the
/// setpoint's speed is min(vmax, braking speed for the distance left), reached
/// with at most `acc`. The braking speed is the discrete form of sqrt(2·acc·d)
/// (see step()), at most acc·dt/2 slower than FakeDevice's, so a move ends
/// without a jump in speed. That gives a trapezoid (or a triangle for short
/// moves), handles a new target mid-move (it brakes and turns round when
/// needed) and needs no pre-planned profile, so retargeting at 200 Hz is
/// cheap. No heap, no state beyond a few floats.
class Trajectory {
 public:
  /// Stand still at `pos`, speed 0.
  void reset(float pos);
  /// Head for `target`, with the speed also capped at `vel_cap` (> 0; infinity = no cap).
  void moveTo(float target, float vel_cap = INFINITY);
  /// Run at `vel` (ramping at acc). The caller checks |vel| against the limit.
  void runAt(float vel);
  /// Freeze the setpoint where it is now (speed 0 at once).
  void hold();
  /// Ramp the speed down to 0 at acc, then hold. No-op while holding.
  void decel();
  /// The position frame moved by `delta` (SET_ZERO).
  void shift(float delta);
  /// Advance `dt` seconds with the limits `vel_limit` and `acc` (both > 0).
  void step(float dt, float vel_limit, float acc);

  float position() const { return sp_; }
  float velocity() const { return sp_vel_; }
  float acceleration() const { return sp_acc_; }
  float target() const { return target_; }
  float targetVelocity() const { return target_vel_; }
  float velocityCap() const { return vel_cap_; }
  TrajectoryMode mode() const { return mode_; }

  /// Distance a decel stop from speed `v` takes: v² / 2a.
  static float stopDistance(float v, float acc) { return v * v / (2.0f * acc); }
  /// Time a rest-to-rest move of `distance` takes with the trapezoid (s).
  static float moveTime(float distance, float vel, float acc);

 private:
  float sp_ = 0.0f;
  float sp_vel_ = 0.0f;
  float sp_acc_ = 0.0f;
  float target_ = 0.0f;
  float target_vel_ = 0.0f;
  float vel_cap_ = INFINITY;
  TrajectoryMode mode_ = TrajectoryMode::Hold;
};

}  // namespace robosim
