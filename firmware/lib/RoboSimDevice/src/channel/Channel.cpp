#include "Channel.h"

#include <float.h>
#include <string.h>

namespace robosim {

const char* const Channel::kGainNames[] = {"kp", "ki", "kd", "i_max"};

Channel::Channel(IMotor& motor, IEncoder& encoder, IController& controller)
    : motor_(motor), encoder_(encoder), controller_(controller) {}

#if ROBOSIM_DUAL_ENCODER
void Channel::setJointEncoder(IEncoder* encoder) {
  encoder2_ = encoder;
  use2_ = encoder != nullptr;
  scale2_ = 1.0f;
  offset2_ = 0.0f;
  if (!use2_) pid_source_ = PidSource::Motor;
}

bool Channel::setPidSource(PidSource source) {
  if (enabled_ || (source == PidSource::Joint && !use2_)) return false;
  pid_source_ = source;
  return true;
}
#endif

#if ROBOSIM_DUAL_ENCODER || ROBOSIM_TEST_MOVE
Result Channel::configureExtras(const JointExtras& extras) {
  if (enabled_) return Result::Config;
#if ROBOSIM_DUAL_ENCODER
  if (extras.encoder2 && encoder2_ == nullptr) return Result::Config;
  if (extras.encoder2 && (!isfinite(extras.ratio2) || extras.ratio2 == 0.0f)) {
    return Result::Config;
  }
  if (extras.pid_source == PidSource::Joint) {
    if (!extras.encoder2) return Result::Config;
    // A servo closes its own loop on its own pot: it can't follow the joint.
    if (motor_.capabilities().position_output) return Result::NotSupported;
  }
#else
  if (extras.encoder2 || extras.pid_source == PidSource::Joint) return Result::NotSupported;
#endif
#if ROBOSIM_TEST_MOVE
  if (!isfinite(extras.test_move_max) || extras.test_move_max < 0.0f) return Result::Config;
  test_move_max_ = extras.test_move_max;
#endif
#if ROBOSIM_DUAL_ENCODER
  const bool use = extras.encoder2;
  const float scale = use ? extras.ratio2 : 1.0f;
  if (use != use2_ || scale != scale2_) offset2_ = 0.0f;  // a new frame for pos2
  use2_ = use;
  scale2_ = scale;
  pid_source_ = use ? extras.pid_source : PidSource::Motor;
  measure();
#endif
  return Result::Ok;
}
#endif

Result Channel::checkEnable() {
  if (!motor_.capabilities().present()) return Result::NoMotor;
  if (testMoveActive()) return Result::Config;
  return Result::Ok;
}

#if ROBOSIM_GET_GAINS
bool Channel::gain(const char* name, float* value) const {
  if (name == nullptr) return false;
  if (strcmp(name, "kp") == 0) {
    *value = gains_.kp;
  } else if (strcmp(name, "ki") == 0) {
    *value = gains_.ki;
  } else if (strcmp(name, "kd") == 0) {
    *value = gains_.kd;
  } else if (strcmp(name, "i_max") == 0) {
    *value = gains_.i_max;
  } else {
    return false;
  }
  return true;
}
#endif

bool Channel::begin() {
  motor_.disable();
  enabled_ = false;
#if ROBOSIM_TEST_MOVE
  tm_running_ = false;
  tm_done_ = false;
#endif
  bool ok = encoder_.begin();
#if ROBOSIM_DUAL_ENCODER
  if (encoder2_ != nullptr) ok = encoder2_->begin() && ok;
#endif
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
  const MotorCapabilities caps = motor_.capabilities();
  if (!caps.present()) {
    return Result::NoMotor;
  }
  if (testMoveActive()) {
    return Result::Config;
  }
  if (!enabled_) {
    // Powered first: an RC servo jumps to its park angle, which its commanded
    // encoder then reads, so the channel holds there.
    motor_.enable();
    measure();
    traj_.reset(pos_);
    controller_.setOutputLimit(caps.max_output);
    controller_.reset();
    u_ = 0.0f;
    if (caps.position_output) {
      u_ = pos_;  // where it is: never 0, the middle of its travel
    }
    motor_.setOutput(u_);
  }
  traj_.hold();
  enabled_ = true;
  needs_enable_ = false;
  return Result::Ok;
}

Result Channel::setPosition(double pos, double vel_max) {
  if (!motor_.capabilities().present()) {
    return Result::NoMotor;
  }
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
  if (!motor_.capabilities().present()) {
    return Result::NoMotor;
  }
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
#if ROBOSIM_TEST_MOVE
  if (tm_running_) {  // any STOP, DISABLE or fault ends it, motor off
    finishTestMove(TestMoveEnd::Stopped);
    return;
  }
#endif
  if (mode == StopMode::Disable) {
    if (!motor_.capabilities().position_output) {
      motor_.setOutput(0.0f);  // (0 is a position for a servo: off is enough)
    }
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
  float shift2 = shift;  // how far pos2 moves
#if ROBOSIM_DUAL_ENCODER
  if (use2_) {  // both encoders read `pos` now
    shift2 = pos - pos2_;
    if (pid_source_ == PidSource::Joint) {
      offset2_ += shift;
      offset_ += shift2;
    } else {
      offset_ += shift;
      offset2_ += shift2;
    }
  } else {
    offset_ += shift;
  }
  pos2_ += shift2;
#else
  offset_ += shift;
#endif
#if ROBOSIM_TEST_MOVE
  tm_start_ += shift;  // a SET_ZERO during a TEST_MOVE isn't motion
  tm_start2_ += shift2;
#else
  (void)shift2;
#endif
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
#if ROBOSIM_DUAL_ENCODER
  if (encoder2_ != nullptr) encoder2_->update(dt);
#endif
  measure();

  bool healthy = encoder_.healthy();
#if ROBOSIM_DUAL_ENCODER
  if (use2_ && !encoder2_->healthy()) healthy = false;
#endif
  if (!healthy) {
    raiseFault(Fault::Encoder);
  }
#if ROBOSIM_TEST_MOVE
  if (tm_running_) {
    stepTestMove(dt);
    return;
  }
#endif
  const MotorCapabilities caps = motor_.capabilities();
  if (!enabled_) {
    traj_.reset(pos_);
    u_ = 0.0f;
    if (!caps.position_output) {
      motor_.setOutput(0.0f);
    }
    return;
  }

  traj_.step(dt, loop_.vel, loop_.acc);

  const float sp_vel = traj_.velocity();
  const bool outside =
      (pos_ > loop_.max && sp_vel > 0.0f) || (pos_ < loop_.min && sp_vel < 0.0f);
  const bool overspeed = fabs(vel_) > kOverspeedFactor * loop_.vel;
  if (outside || overspeed) {
    raiseFault(Fault::Limit);
  } else if (fabs(traj_.position() - followedPosition(caps)) > following_limit_) {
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
    case Signal::Position2:
      return position2();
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
  const float motor_pos = encoder_.position() + offset_;
  const float motor_vel = encoder_.velocity();
#if ROBOSIM_DUAL_ENCODER
  if (use2_) {
    const float joint_pos = encoder2_->position() * scale2_ + offset2_;
    if (pid_source_ == PidSource::Joint) {
      pos_ = joint_pos;
      vel_ = encoder2_->velocity() * scale2_;
      pos2_ = motor_pos;
    } else {
      pos_ = motor_pos;
      vel_ = motor_vel;
      pos2_ = joint_pos;
    }
    return;
  }
  pos2_ = motor_pos;
#endif
  pos_ = motor_pos;
  vel_ = motor_vel;
}

float Channel::followedPosition(const MotorCapabilities& caps) const {
#if ROBOSIM_DUAL_ENCODER
  // A servo's `pos` is its commanded angle, always on target: the joint
  // encoder is what tells whether it got there.
  if (caps.position_output && use2_ && pid_source_ == PidSource::Motor) return pos2_;
#else
  (void)caps;
#endif
  return pos_;
}

#if ROBOSIM_TEST_MOVE
Result Channel::testMove(double travel, float duty, uint32_t timeout_ms) {
  const MotorCapabilities caps = motor_.capabilities();
  if (!caps.present()) return Result::NoMotor;
  if (caps.position_output) return Result::NotSupported;  // a servo has no open loop
  if (fault_ != Fault::None) return Result::Faulted;
  if (enabled_ || tm_running_) return Result::Config;
  if (!(test_move_max_ > 0.0f)) return Result::Config;
  // The device's own bounds, whatever the decoder let through (SAFETY).
  if (!isfinite(travel) || travel == 0.0 || !(duty > 0.0f) || duty > kTestMoveDutyCap ||
      timeout_ms < 1 || timeout_ms > kTestMoveMsCap) {
    return Result::Invalid;
  }
  if (fabs(travel) > static_cast<double>(test_move_max_)) return Result::Limit;
  float full = caps.max_output;
  if (caps.velocity_output && loop_.vel < full) full = loop_.vel;  // a stepper: of limits.vel
  tm_u_ = (travel > 0.0 ? 1.0f : -1.0f) * duty * full;
  tm_travel_ = static_cast<float>(fabs(travel));
  tm_timeout_s_ = static_cast<float>(timeout_ms) / 1000.0f;
  tm_elapsed_s_ = 0.0f;
  motor_.enable();
  measure();
  traj_.reset(pos_);
  controller_.reset();
  tm_start_ = pos_;
  tm_start2_ = position2();
  tm_running_ = true;
  tm_done_ = false;
  enabled_ = true;  // STATUS shows it; the watchdog and E-stop stop it like any motion
  u_ = tm_u_;
  motor_.setOutput(u_);
  return Result::Ok;
}

void Channel::stepTestMove(float dt) {
  tm_elapsed_s_ += dt;
  const float moved = pos_ - tm_start_;
  const float moved2 = position2() - tm_start2_;
  bool far = fabs(moved) >= tm_travel_;
#if ROBOSIM_DUAL_ENCODER
  far = far || (use2_ && fabs(moved2) >= tm_travel_);
#else
  (void)moved2;
#endif
  if (fabs(vel_) > kOverspeedFactor * loop_.vel) {
    raiseFault(Fault::Limit);  // ends it: stopped
  } else if (far) {
    finishTestMove(TestMoveEnd::Travel);
  } else if (tm_elapsed_s_ >= tm_timeout_s_) {
    finishTestMove(TestMoveEnd::Timeout);
  } else {
    motor_.setOutput(tm_u_);
  }
}

void Channel::finishTestMove(TestMoveEnd end) {
  tm_running_ = false;
  motor_.setOutput(0.0f);
  motor_.disable();
  enabled_ = false;
  u_ = 0.0f;
  controller_.reset();
  measure();
  traj_.reset(pos_);
  tm_result_.end = end;
  tm_result_.moved = pos_ - tm_start_;
#if ROBOSIM_DUAL_ENCODER
  tm_result_.has_moved2 = use2_;
#else
  tm_result_.has_moved2 = false;
#endif
  tm_result_.moved2 = position2() - tm_start2_;
  tm_result_.ms = static_cast<uint32_t>(lround(tm_elapsed_s_ * 1000.0f));
  tm_done_ = true;
}

bool Channel::takeTestMoveDone(TestMoveResult& result) {
  if (!tm_done_) return false;
  tm_done_ = false;
  result = tm_result_;
  return true;
}
#endif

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
