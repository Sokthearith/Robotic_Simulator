#include "Channel.h"

#include <float.h>
#include <string.h>

namespace robosim {

const char* const Channel::kGainNames[] = {"kp", "ki", "kd", "i_max"};

Channel::Channel(IMotor& motor, IEncoder& encoder, IController& controller)
    : motor_(motor), encoder_(encoder), controller_(controller) {}

bool Channel::begin() {
  motor_.disable();
  enabled_ = false;
  const bool ok = encoder_.begin();
  controller_.setGains(gains_);
  controller_.setOutputLimit(motor_.capabilities().max_output);
  controller_.reset();
  measure();
  traj_.reset(pos_);
  return ok;
}

Result Channel::configure(const Limits& limits, const PidGains& pid, StopMode stop_mode) {
  if (enabled_ || !limits.valid() || !pid.valid()) {
    return Result::Config;
  }
  setLimits(limits);
  gains_ = pid;
  stop_mode_ = stop_mode;
  controller_.setGains(gains_);
  controller_.setOutputLimit(motor_.capabilities().max_output);
  return Result::Ok;
}

Result Channel::configure(const Limits& limits, StopMode stop_mode) {
  return configure(limits, gains_, stop_mode);
}

Result Channel::configure(const Limits& limits, const PidGains* pid, StopMode stop_mode) {
  return configure(limits, pid != nullptr ? *pid : gains_, stop_mode);
}

Result Channel::setGains(const GainSetting* gains, uint8_t count) {
  PidGains next = gains_;
  for (uint8_t i = 0; i < count; ++i) {
    const double v = gains[i].value;
    const char* name = gains[i].name;
    // Finite and >= 0 as sent, and still finite as a float (1e300 isn't).
    if (name == nullptr || !isfinite(v) || !(v >= 0.0) || !isfinite(static_cast<float>(v))) {
      return Result::Invalid;
    }
    const float f = static_cast<float>(v);
    if (strcmp(name, "kp") == 0) {
      next.kp = f;
    } else if (strcmp(name, "ki") == 0) {
      next.ki = f;
    } else if (strcmp(name, "kd") == 0) {
      next.kd = f;
    } else if (strcmp(name, "i_max") == 0) {
      next.i_max = f;
    } else {
      return Result::Invalid;
    }
  }
  if (!next.valid()) return Result::Invalid;
  gains_ = next;
  controller_.setGains(gains_);  // keeps its integrator, clamped to the new i_max
  return Result::Ok;
}

Result Channel::enable() {
  if (fault_ != Fault::None) {
    return Result::Faulted;
  }
  if (!enabled_) {
    measure();
    traj_.reset(pos_);
    controller_.setOutputLimit(motor_.capabilities().max_output);
    controller_.reset();
    u_ = 0.0f;
    motor_.enable();
    motor_.setOutput(0.0f);
  }
  traj_.hold();
  enabled_ = true;
  needs_enable_ = false;
  return Result::Ok;
}

Result Channel::setPosition(double pos, double vel_max) {
  if (fault_ != Fault::None) {
    return Result::Faulted;
  }
  if (!canMove()) {
    return Result::NotEnabled;
  }
  if (!isfinite(pos) || isnan(vel_max) || !(vel_max > 0.0)) {
    return Result::Invalid;
  }
  // In double, before narrowing: pos is within limits as the host sent them
  // (FakeDevice compares the same way). Rounding to float is monotonic, so
  // the float target stays within the float limits. (On AVR, double is
  // float: this is a float compare there. See Limits in Types.h.)
  if (pos < limits_.min || pos > limits_.max) {
    return Result::Limit;
  }
  // A cap too small for a float still moves, at the slowest float speed.
  float cap = static_cast<float>(vel_max);
  if (!(cap > 0.0f)) {
    cap = FLT_MIN;
  }
  traj_.moveTo(static_cast<float>(pos), cap);
  return Result::Ok;
}

Result Channel::setVelocity(double vel) {
  if (fault_ != Fault::None) {
    return Result::Faulted;
  }
  if (!canMove()) {
    return Result::NotEnabled;
  }
  if (!isfinite(vel)) {
    return Result::Invalid;
  }
  if (fabs(vel) > limits_.vel) {  // in double, before narrowing (as above)
    return Result::Limit;
  }
  traj_.runAt(static_cast<float>(vel));
  return Result::Ok;
}

void Channel::stop(StopMode mode) {
  if (mode == StopMode::Disable) {
    motor_.setOutput(0.0f);
    motor_.disable();
    enabled_ = false;
    u_ = 0.0f;
    controller_.reset();
    measure();
    traj_.reset(pos_);
    return;
  }
  if (!enabled_) {
    return;
  }
  if (mode == StopMode::Hold) {
    traj_.hold();
  } else {
    traj_.decel();
  }
}

Result Channel::setZero(float pos) {
  if (!isfinite(pos)) {
    return Result::Invalid;
  }
  measure();
  const float shift = pos - pos_;
  offset_ += shift;
  pos_ += shift;
  traj_.shift(shift);
  controller_.shift(shift);
  homed_ = true;
  return Result::Ok;
}

void Channel::raiseFault(Fault code) {
  if (code == Fault::None) {
    return;
  }
  latch(code);
  doFaultAction(code);
}

void Channel::clearFault() {
  if (fault_ != Fault::None) {
    fault_ = Fault::None;
    fault_new_ = false;
    needs_enable_ = true;
  }
}

bool Channel::takeNewFault(Fault& code) {
  if (!fault_new_) {
    return false;
  }
  fault_new_ = false;
  code = fault_;
  return true;
}

void Channel::update(float dt) {
  if (!(dt > 0.0f)) {
    return;
  }
  encoder_.update(dt);
  measure();

  if (!encoder_.healthy()) {
    raiseFault(Fault::Encoder);
  }
  if (!enabled_) {
    traj_.reset(pos_);
    u_ = 0.0f;
    motor_.setOutput(0.0f);
    return;
  }

  traj_.step(dt, loop_.vel, loop_.acc);

  const float sp_vel = traj_.velocity();
  const bool outside =
      (pos_ > loop_.max && sp_vel > 0.0f) || (pos_ < loop_.min && sp_vel < 0.0f);
  const bool overspeed = fabs(vel_) > kOverspeedFactor * loop_.vel;
  if (outside || overspeed) {
    raiseFault(Fault::Limit);
  } else if (fabs(traj_.position() - pos_) > following_limit_) {
    raiseFault(Fault::FollowingError);
  }
  if (!enabled_) {
    return;  // the fault disabled the channel
  }

  u_ = controller_.update(traj_.position(), pos_, dt);
  motor_.setOutput(u_);
}

float Channel::telemetry(Signal signal) const {
  switch (signal) {
    case Signal::Position:
      return position();
    case Signal::Velocity:
      return velocity();
    case Signal::Current:
      return current();
    case Signal::Error:
      return error();
    case Signal::Output:
      return output();
  }
  return 0.0f;
}

float Channel::output() const {
  const float max = motor_.capabilities().max_output;
  if (!enabled_ || !(max > 0.0f) || !isfinite(max)) {
    return 0.0f;
  }
  const float out = u_ / max;
  return out > 1.0f ? 1.0f : (out < -1.0f ? -1.0f : out);
}

void Channel::measure() {
  pos_ = encoder_.position() + offset_;
  vel_ = encoder_.velocity();
}

void Channel::setLimits(const Limits& limits) {
  limits_ = limits;
  loop_.min = static_cast<float>(limits.min);
  loop_.max = static_cast<float>(limits.max);
  loop_.vel = static_cast<float>(limits.vel);
  loop_.acc = static_cast<float>(limits.acc);
}

void Channel::latch(Fault code) {
  if (fault_ == Fault::None) {
    fault_ = code;
    fault_new_ = true;
  }
}

void Channel::doFaultAction(Fault code) {
  switch (code) {
    case Fault::Limit:
      stop(StopMode::Decel);
      break;
    case Fault::Watchdog:
      stop(stop_mode_);
      break;
    default:
      stop(StopMode::Disable);
      break;
  }
}

}  // namespace robosim
