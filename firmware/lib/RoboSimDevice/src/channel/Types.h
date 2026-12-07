// Shared value types of the channel core: limits, gains, stop modes, faults
// and result codes. Units are SI at the actuator (rad or m, /s, /s²), as in
// CONFIGURE_JOINT (DEVICE_PROTOCOL.md §3). No robot geometry lives here.
#pragma once

#include <cmath>
#include <cstdint>

namespace robosim {

constexpr float kTwoPi = 6.28318530717958647692f;

/// What a channel does when it is told to stop (STOP `mode`, CONFIGURE_JOINT `stop_mode`).
enum class StopMode : uint8_t {
  Decel,    ///< ramp the setpoint down at `limits.acc`, then hold there (stays enabled)
  Hold,     ///< freeze the setpoint where it is now and hold it (stays enabled)
  Disable,  ///< motor off at once
};

/// A latched per-channel fault (DEVICE_PROTOCOL.md §6). `None` means no fault.
enum class Fault : uint8_t {
  None,
  Watchdog,
  Limit,
  FollowingError,
  Encoder,
  Overcurrent,
  Overtemp,
  Undervoltage,
  Estop,
};

/// The answer to a channel request. The device turns everything but `Ok`
/// into a NACK: `Faulted` uses the latched fault's own code (`Channel::fault()`).
enum class Result : uint8_t {
  Ok,
  NotEnabled,  ///< NACK NOT_ENABLED: disabled, or a cleared fault still needs ENABLE
  Limit,       ///< NACK LIMIT: target or speed outside the configured limits
  Config,      ///< NACK CONFIG: bad configuration, or CONFIGURE_JOINT while enabled
  Invalid,     ///< NACK INVALID: not a finite number, or vel_max <= 0
  Faulted,     ///< NACK <fault code>: a fault is latched
};

/// limits {min, max, vel, acc} from CONFIGURE_JOINT. The defaults are FakeDevice's.
struct Limits {
  float min = -kTwoPi;  ///< rad (or m)
  float max = kTwoPi;   ///< rad (or m)
  float vel = 6.0f;     ///< rad/s, > 0
  float acc = 30.0f;    ///< rad/s², > 0

  /// The protocol's rule: finite, min < max, vel > 0, acc > 0.
  bool valid() const {
    return std::isfinite(min) && std::isfinite(max) && std::isfinite(vel) &&
           std::isfinite(acc) && min < max && vel > 0.0f && acc > 0.0f;
  }
};

/// pid {kp, ki, kd, i_max} from CONFIGURE_JOINT.
///
/// The controller output is in the motor's command unit (`IMotor::setOutput`).
/// `i_max` bounds the integral term's contribution to that output (|ki·∫e dt| <= i_max);
/// infinity means no bound (the protocol's `i_max` omitted).
///
/// The default kp = 50 /s is 1 / FakeDevice's LAG_S: with a velocity-commanded
/// motor (a stepper's step rate, or SimMotor) the closed loop is then the same
/// first-order lag behind the trajectory as FakeDevice's plant.
struct PidGains {
  float kp = 50.0f;
  float ki = 0.0f;
  float kd = 0.0f;
  float i_max = INFINITY;

  bool valid() const {
    return std::isfinite(kp) && std::isfinite(ki) && std::isfinite(kd) && kp >= 0.0f &&
           ki >= 0.0f && kd >= 0.0f && !std::isnan(i_max) && i_max >= 0.0f;
  }
};

/// The protocol's fault code (DEVICE_PROTOCOL.md §6), or nullptr for `None`.
inline const char* faultCode(Fault f) {
  switch (f) {
    case Fault::Watchdog:
      return "WATCHDOG";
    case Fault::Limit:
      return "LIMIT";
    case Fault::FollowingError:
      return "FOLLOWING_ERROR";
    case Fault::Encoder:
      return "ENCODER";
    case Fault::Overcurrent:
      return "OVERCURRENT";
    case Fault::Overtemp:
      return "OVERTEMP";
    case Fault::Undervoltage:
      return "UNDERVOLTAGE";
    case Fault::Estop:
      return "ESTOP";
    case Fault::None:
      break;
  }
  return nullptr;
}

/// The protocol's stop-mode word ("decel", "hold", "disable").
inline const char* stopModeName(StopMode m) {
  switch (m) {
    case StopMode::Hold:
      return "hold";
    case StopMode::Disable:
      return "disable";
    case StopMode::Decel:
      break;
  }
  return "decel";
}

}  // namespace robosim
