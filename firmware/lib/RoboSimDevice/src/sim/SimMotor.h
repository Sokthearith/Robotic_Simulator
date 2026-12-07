// SimMotor: a simulated velocity-commanded actuator (the plant), for tests and
// the PC build (native_device).
//
// It behaves like an ideal closed-loop stepper: setOutput(u) is a speed in
// rad/s and the shaft integrates it. With the default gains (kp = 1 / kSimLagS,
// ki = kd = 0) the Channel's loop around it is the plant of FakeDevice
// (hardware/devices/fake.py): the motor follows the trajectory with a
// first-order lag of LAG_S = 20 ms.
#pragma once

#include "../compat.h"

#include "../channel/IMotor.h"

namespace robosim {

/// FakeDevice's LAG_S (s): the closed-loop time constant with kp = 1 / kSimLagS.
constexpr float kSimLagS = 0.02f;

class SimMotor : public IMotor {
 public:
  /// Default speed limit of the simulated driver (rad/s).
  static constexpr float kDefaultMaxOutput = 50.0f;

  explicit SimMotor(float max_output = kDefaultMaxOutput, float position = 0.0f)
      : max_output_(max_output), pos_(position) {}

  // IMotor
  void enable() override;
  void disable() override;
  bool enabled() const override { return enabled_; }
  void setOutput(float u) override;
  MotorCapabilities capabilities() const override;
  /// A toy current (A): holding current plus a term for speed. 0 when disabled.
  float current() const override;

  /// Advance the physics by `dt` seconds with the last output.
  void step(float dt);

  /// The shaft: true position (rad) and speed (rad/s).
  float position() const { return pos_; }
  float velocity() const { return vel_; }
  /// The last accepted command (0 while disabled).
  float output() const { return u_; }

  // --- test hooks -------------------------------------------------------------
  /// Block the shaft (a stall or a collision): it stops moving whatever the
  /// command, so a following error builds up.
  void setBlocked(bool blocked) { blocked_ = blocked; }
  bool blocked() const { return blocked_; }
  /// Make the shaft run at `vel` whatever the command, enabled or not
  /// (a driver gone wrong). NaN turns it off.
  void setRunaway(float vel) { runaway_ = vel; }
  /// Put the shaft somewhere (as if turned by hand while unpowered).
  void setPosition(float pos) { pos_ = pos; }

 private:
  float max_output_;
  float pos_;
  float vel_ = 0.0f;
  float u_ = 0.0f;
  float runaway_ = NAN;
  bool enabled_ = false;
  bool blocked_ = false;
};

}  // namespace robosim
