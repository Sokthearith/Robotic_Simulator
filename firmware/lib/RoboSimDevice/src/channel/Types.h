// Shared value types of the channel core: limits, gains, stop modes, faults
// and result codes. Units are SI at the actuator (rad or m, /s, /s²), as in
// CONFIGURE_JOINT (DEVICE_PROTOCOL.md §3). No robot geometry lives here.
#pragma once

#include <stdint.h>

#include "../compat.h"
#include "../config.h"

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
  Driver,  ///< a drive with its own loop reports an error or went silent (P5, ADR-0014)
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
  NoMotor,       ///< NACK NO_MOTOR: an encoder-only channel (Phase 7, ADR-0026)
  NotSupported,  ///< NACK NOT_SUPPORTED: this channel can't do that (Phase 7)
};

/// Which encoder the PID and the following-error check follow (CONFIGURE_JOINT
/// `pid_source`, Phase 7, ADR-0025). Joint needs a joint encoder (encoder2).
enum class PidSource : uint8_t { Motor, Joint };

/// limits {min, max, vel, acc} from CONFIGURE_JOINT. The defaults are FakeDevice's.
///
/// Kept in double, as the host sent them: a SET_POSITION target or a
/// SET_VELOCITY speed is compared with them before it is narrowed to float, so
/// `vel 6.0000001` against a 6 rad/s limit is refused, as FakeDevice refuses
/// it (DEVICE_PROTOCOL.md §6). The control loop works on float copies.
/// On AVR a double is a 32-bit float (compat.h): there this compare is a float
/// compare, and a value within a float's rounding of a limit isn't told apart.
struct Limits {
  double min = -2.0 * 3.14159265358979323846;  ///< rad (or m)
  double max = 2.0 * 3.14159265358979323846;   ///< rad (or m)
  double vel = 6.0;                            ///< rad/s, > 0
  double acc = 30.0;                           ///< rad/s², > 0

  /// The protocol's rule: finite, min < max, vel > 0, acc > 0. It must also
  /// hold for the float copies the control loop uses (no overflow to infinity,
  /// no speed that rounds to 0).
  bool valid() const {
    const float fmin = static_cast<float>(min);
    const float fmax = static_cast<float>(max);
    const float fvel = static_cast<float>(vel);
    const float facc = static_cast<float>(acc);
    return isfinite(min) && isfinite(max) && isfinite(vel) && isfinite(acc) && min < max &&
           vel > 0.0 && acc > 0.0 && isfinite(fmin) && isfinite(fmax) && isfinite(fvel) &&
           isfinite(facc) && fmin < fmax && fvel > 0.0f && facc > 0.0f;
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
    return isfinite(kp) && isfinite(ki) && isfinite(kd) && kp >= 0.0f && ki >= 0.0f &&
           kd >= 0.0f && !isnan(i_max) && i_max >= 0.0f;
  }
};

/// One gain of a SET_GAINS (DEVICE_PROTOCOL.md §3, ADR-0011): a name from
/// the channel's `gains` list and its new value (finite, >= 0, as sent).
struct GainSetting {
  const char* name;
  double value;
};

/// What a channel reports in STATUS: enabled, homed, and its latched fault.
struct ChannelState {
  bool enabled;
  bool homed;
  Fault fault;
  /// false: an encoder-only channel (NullMotor, Phase 7, ADR-0026). ENABLE
  /// for it alone is NACK NO_MOTOR; ENABLE for every channel skips it.
  bool has_motor = true;
};

/// A value a channel streams in TELEMETRY (the protocol's `pos`, `vel`,
/// `cur`, `err`, `out`, `pos2`; see Channel for what each one is).
/// Position2: the other encoder (Phase 7, ADR-0025); `pos` itself without one.
enum class Signal : uint8_t { Position, Velocity, Current, Error, Output, Position2 };

#if ROBOSIM_DUAL_ENCODER || ROBOSIM_TEST_MOVE
/// CONFIGURE_JOINT's Phase 7 fields, checked by the device (IChannel::configureExtras).
struct JointExtras {
  /// `encoder2` given: use the joint encoder (ADR-0025).
  bool encoder2 = false;
  /// pos2 = joint encoder × ratio2 (its `ratio`, negated by `invert`). Finite, not 0.
  float ratio2 = 1.0f;
  /// `pid_source`: which encoder the PID and the following-error check follow.
  PidSource pid_source = PidSource::Motor;
  /// `test_move_max` (ADR-0029): the largest |travel| of a TEST_MOVE; 0: refused.
  float test_move_max = 0.0f;
};
#endif

#if ROBOSIM_TEST_MOVE
/// How a TEST_MOVE ended (TEST_MOVE_DONE `end`).
enum class TestMoveEnd : uint8_t {
  Travel,   ///< an encoder moved |travel|
  Timeout,  ///< timeout_ms passed first
  Stopped,  ///< STOP, DISABLE, E-stop, the watchdog or a fault
};

/// A finished TEST_MOVE, for TEST_MOVE_DONE (IChannel::takeTestMoveDone).
struct TestMoveResult {
  TestMoveEnd end;
  float moved;      ///< how far `pos` moved (channel units)
  bool has_moved2;  ///< the channel uses a second encoder
  float moved2;     ///< how far `pos2` moved
  uint32_t ms;      ///< how long the motor ran
};

/// The device's own bounds on a TEST_MOVE, whatever the host asks (SAFETY):
/// at most this duty (a fraction of the motor's output) and this long.
constexpr float kTestMoveDutyCap = 0.3f;
constexpr uint32_t kTestMoveMsCap = 2000;
#endif

/// The protocol's fault code (DEVICE_PROTOCOL.md §6), or nullptr for `None`.
ROBOSIM_NO_SWITCH_TABLE inline const char* faultCode(Fault f) {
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
    case Fault::Driver:
      return "DRIVER";
    case Fault::None:
      break;
  }
  return nullptr;
}

/// The protocol's stop-mode word ("decel", "hold", "disable").
ROBOSIM_NO_SWITCH_TABLE inline const char* stopModeName(StopMode m) {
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
