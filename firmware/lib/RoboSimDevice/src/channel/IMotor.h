// IMotor: one actuator driver (HARDWARE_ABSTRACTION.md §6).
#pragma once

#include <stdint.h>

namespace robosim {

/// What a motor driver can do. Reported once; it never changes at run time.
struct MotorCapabilities {
  /// |setOutput(u)| is clamped to this. The controller's output limit.
  float max_output = 1.0f;
  /// true: `u` is a velocity command in rad/s (a stepper's step rate).
  /// false: `u` is a normalised effort, -1 .. 1 (PWM duty, current).
  bool velocity_output = false;
  /// `current()` reads a real sensor.
  bool current_sense = false;
  /// true: `u` is a position (rad or m) the motor goes to by itself, an RC
  /// servo (Phase 7, ADR-0026). The channel's controller passes the setpoint
  /// through (PassThroughController), and the channel never sends 0 to stop
  /// it (that would be a jump to the middle).
  bool position_output = false;
  /// false: there is no motor (NullMotor, max_output 0): an encoder-only
  /// channel. ENABLE, motion and TEST_MOVE are refused with NO_MOTOR
  /// (ADR-0026). A function, not a field: a smaller struct keeps the Mega's
  /// RAM budget (avr-gcc copies it from RAM).
  bool present() const { return max_output > 0.0f; }
};

class IMotor {
 public:
  virtual ~IMotor() = default;

  /// Power the driver. Output starts at 0.
  virtual void enable() = 0;
  /// Unpower the driver at once. Output goes to 0.
  virtual void disable() = 0;
  virtual bool enabled() const = 0;
  /// Command the motor. Clamped to ±max_output. Ignored while disabled.
  virtual void setOutput(float u) = 0;
  virtual MotorCapabilities capabilities() const = 0;
  /// Motor current (A), when `capabilities().current_sense`; else an estimate or 0.
  virtual float current() const { return 0.0f; }
};

}  // namespace robosim
