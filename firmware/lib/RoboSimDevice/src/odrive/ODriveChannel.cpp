#include "ODriveChannel.h"

#include <float.h>
#include <stdio.h>
#include <string.h>

#include <new>

#include "../compat.h"
#include "../protocol/decoder.h"

namespace robosim {

namespace cs = cansimple;

namespace {

const char* const kMotors[] = {"odrive_can"};
const char* const kEncoders[] = {"odrive"};
const char* const kControl[] = {"position", "velocity"};
const protocol::TelemetryField kTelemetry[] = {
    protocol::TelemetryField::Pos, protocol::TelemetryField::Vel, protocol::TelemetryField::Err,
    protocol::TelemetryField::Cur,
#if ROBOSIM_DUAL_ENCODER
    protocol::TelemetryField::Pos2,  // listed with a joint encoder (setJointEncoder)
#endif
};

/// The ODrive's own loop rate, reported as the channel's max_rate_hz.
constexpr uint32_t kODriveLoopHz = 8000;
/// The lookahead of a velocity setpoint is stepped at most this many times.
constexpr uint32_t kMaxLookaheadSteps = 100;

/// t += step, stopping at the largest value instead of wrapping.
void grow(uint32_t& t, uint32_t step) { t = t > UINT32_MAX - step ? UINT32_MAX : t + step; }

uint32_t ms(uint16_t value) { return static_cast<uint32_t>(value) * 1000u; }

}  // namespace

// ---- ODriveBus ----------------------------------------------------------------------

namespace {

// ODriveBus::of()'s pool: static storage, built on first use (ODriveBus holds a
// reference, so it has no default constructor).
alignas(ODriveBus) unsigned char g_bus_storage[ODriveBus::kMaxBuses][sizeof(ODriveBus)];
ODriveBus* g_buses[ODriveBus::kMaxBuses] = {};

}  // namespace

ODriveBus* ODriveBus::of(ICanBus& can) {
  for (ODriveBus* bus : g_buses) {
    if (bus != nullptr && &bus->can_ == &can && bus->count_ > 0) {
      return bus;
    }
  }
  for (uint8_t i = 0; i < kMaxBuses; ++i) {
    if (g_buses[i] == nullptr || g_buses[i]->count_ == 0) {
      if (g_buses[i] != nullptr) {
        g_buses[i]->~ODriveBus();
      }
      g_buses[i] = new (g_bus_storage[i]) ODriveBus(can);
      return g_buses[i];
    }
  }
  return nullptr;
}

bool ODriveBus::begin() {
  if (!begun_) {
    begun_ = true;
    // The caller may have started the bus already (P5-T12's Arduino API does).
    begin_ok_ = can_.healthy() || can_.begin();
  }
  return begin_ok_;
}

void ODriveBus::detach(ODriveChannel* channel) {
  for (uint8_t i = 0; i < count_; ++i) {
    if (channels_[i] == channel) {
      for (uint8_t j = i; j + 1 < count_; ++j) {
        channels_[j] = channels_[j + 1];
      }
      channels_[--count_] = nullptr;
      return;
    }
  }
}

int ODriveBus::attach(ODriveChannel* channel) {
  if (channel == nullptr || count_ >= kMaxAxes) {
    return -1;
  }
  for (uint8_t i = 0; i < count_; ++i) {
    if (channels_[i]->nodeId() == channel->nodeId()) {
      return -1;
    }
  }
  channels_[count_] = channel;
  return count_++;
}

void ODriveBus::service() {
  CanFrame frame;
  for (uint8_t n = 0; n < kMaxFramesPerService && can_.receive(&frame); ++n) {
    if (frame.extended || frame.rtr) {
      continue;  // CANSimple 0.5 uses standard ids; a remote frame is another host's request
    }
    const uint8_t node = cs::nodeOf(frame.id);
    bool claimed = false;
    for (uint8_t i = 0; i < count_; ++i) {
      if (channels_[i]->nodeId() == node) {
        channels_[i]->onFrame(frame);
        claimed = true;
        break;
      }
    }
    if (!claimed) {
      ++unclaimed_;
    }
  }
}

// ---- ODriveChannel --------------------------------------------------------------------

const char* const ODriveChannel::kGainNames[] = {"pos_gain", "vel_gain", "vel_integrator_gain"};

bool ODriveChannel::Every::due(uint32_t step_us, uint32_t period_us) {
  if (period_us == 0) {
    return false;
  }
  wait_us -= static_cast<int32_t>(step_us);
  if (wait_us > 0) {
    return false;
  }
  wait_us += static_cast<int32_t>(period_us);
  if (wait_us <= 0) {
    wait_us = static_cast<int32_t>(period_us);  // after a long stall: once, not a burst
  }
  return true;
}

bool ODriveChannel::NodeCheck::configure(const char* motor, const char* /*encoder*/) {
  reason_[0] = '\0';
  if (!protocol::hasSetting(motor, "node_id")) {
    return true;  // none: the compiled-in one
  }
  const unsigned mine = channel_.nodeId();
  int64_t id = 0;
  if (!protocol::settingInt(motor, "node_id", &id)) {
    // null, a string, a bool, a fraction, an array, an object
    snprintf(reason_, sizeof(reason_), "node_id must be an integer (this firmware drives node %u)",
             mine);
    return false;
  }
  if (id == static_cast<int64_t>(mine)) {
    return true;
  }
  // The profile and the firmware disagree: refuse at connect, naming both.
  if (id >= 0 && id <= 1000000) {
    snprintf(reason_, sizeof(reason_), "profile node_id %ld, but this firmware drives node %u",
             static_cast<long>(id), mine);
  } else {
    snprintf(reason_, sizeof(reason_), "node_id must be this firmware's node %u", mine);
  }
  return false;
}

ODriveChannel::ODriveChannel(ICanBus& bus, uint8_t node_id)
    : ODriveChannel(ODriveBus::of(bus), node_id, Config{}) {}

ODriveChannel::ODriveChannel(ICanBus& bus, uint8_t node_id, const Config& config)
    : ODriveChannel(ODriveBus::of(bus), node_id, config) {}

ODriveChannel::ODriveChannel(ODriveBus& bus, uint8_t node_id)
    : ODriveChannel(&bus, node_id, Config{}) {}

ODriveChannel::ODriveChannel(ODriveBus& bus, uint8_t node_id, const Config& config)
    : ODriveChannel(&bus, node_id, config) {}

ODriveChannel::~ODriveChannel() {
  if (bus_ != nullptr && index_ >= 0) {
    bus_->detach(this);
  }
}

ODriveChannel::ODriveChannel(ODriveBus* bus, uint8_t node_id, const Config& config)
    : bus_(bus), node_(static_cast<uint8_t>(node_id & cs::kMaxNodeId)), config_(config) {
  gains_[0] = config.pos_gain;
  gains_[1] = config.vel_gain;
  gains_[2] = config.vel_integrator_gain;
  for (bool& k : known_) {
    k = config.gains_known;
  }
  index_ = bus_ != nullptr ? bus_->attach(this) : -1;
  // Stagger the channels of one bus by 2 ms, so their requests (and the
  // replies) don't all land in the same tick: an MCP2515 has 2 receive buffers.
  const uint32_t stagger = index_ > 0 ? static_cast<uint32_t>(index_) * 2000u : 0u;
  const uint32_t feedback = ms(config_.feedback_period_ms);
  const uint32_t current = ms(config_.current_period_ms);
  feedback_timer_.wait_us = feedback > 0 ? static_cast<int32_t>(stagger % feedback) : 0;
  current_timer_.wait_us = current > 0 ? static_cast<int32_t>((stagger + 1000u) % current) : 0;
  traj_.reset(0.0f);
}

ChannelInfo ODriveChannel::channelInfo() {
  ChannelInfo info;
  info.motor = {kMotors, 1};
  info.encoder = {kEncoders, 1};
  info.control = {kControl, 2};
  info.telemetry = kTelemetry;
  info.telemetry_count = 4;
#if ROBOSIM_DUAL_ENCODER
  if (encoder2_ != nullptr) info.telemetry_count = 5;
#endif
  info.max_rate_hz = kODriveLoopHz;
  info.settings = &node_check_;
  info.gains = {kGainNames, kGainCount};
  return info;
}

bool ODriveChannel::online() const {
  return hb_seen_ && since_heartbeat_us_ <= ms(config_.heartbeat_timeout_ms);
}

// ---- set-up --------------------------------------------------------------------------

bool ODriveChannel::begin() {
  enabled_ = false;
  phase_ = Phase::Off;
  enable_step_ = kEnableSteps;
  bool ok = bus_ != nullptr && index_ >= 0 && bus_->begin();
#if ROBOSIM_DUAL_ENCODER
  if (encoder2_ != nullptr) ok = encoder2_->begin() && ok;
#endif
  sendIdle();  // whatever an earlier run left the axis in (SAFETY.md rule 1)
  measure();
  traj_.reset(pos_);
  return ok;
}

Result ODriveChannel::configure(const Limits& limits, const PidGains* /*pid*/,
                                StopMode stop_mode) {
  if (enabled_ || !limits.valid()) {
    return Result::Config;
  }
  setLimits(limits);
  stop_mode_ = stop_mode;
  return Result::Ok;
}

#if ROBOSIM_GET_GAINS
bool ODriveChannel::gain(const char* name, float* value) const {
  for (uint8_t k = 0; k < kGainCount; ++k) {
    if (name != nullptr && strcmp(name, kGainNames[k]) == 0) {
      if (!known_[k]) return false;  // a placeholder, not the drive's value
      *value = gains_[k];
      return true;
    }
  }
  return false;
}
#endif

#if ROBOSIM_DUAL_ENCODER || ROBOSIM_TEST_MOVE
Result ODriveChannel::configureExtras(const JointExtras& extras) {
  if (enabled_) return Result::Config;
  if (extras.pid_source == PidSource::Joint) return Result::NotSupported;
#if ROBOSIM_DUAL_ENCODER
  if (extras.encoder2 && encoder2_ == nullptr) return Result::Config;
  if (extras.encoder2 && (!isfinite(extras.ratio2) || extras.ratio2 == 0.0f)) {
    return Result::Config;
  }
  const float scale = extras.encoder2 ? extras.ratio2 : 1.0f;
  if (extras.encoder2 != use2_ || scale != scale2_) offset2_ = 0.0f;
  use2_ = extras.encoder2;
  scale2_ = scale;
  measure();
#else
  if (extras.encoder2) return Result::NotSupported;
#endif
  return Result::Ok;  // test_move_max: TEST_MOVE stays NotSupported here
}
#endif

#if ROBOSIM_DUAL_ENCODER
void ODriveChannel::setJointEncoder(IEncoder* encoder) {
  encoder2_ = encoder;
  use2_ = encoder != nullptr;
  scale2_ = 1.0f;
  offset2_ = 0.0f;
}
#endif

void ODriveChannel::setLimits(const Limits& limits) {
  limits_ = limits;
  loop_.min = static_cast<float>(limits.min);
  loop_.max = static_cast<float>(limits.max);
  loop_.vel = static_cast<float>(limits.vel);
  loop_.acc = static_cast<float>(limits.acc);
}

Result ODriveChannel::setGains(const GainSetting* gains, uint8_t count) {
  refusal_[0] = '\0';
  float next[kGainCount] = {gains_[0], gains_[1], gains_[2]};
  bool named[kGainCount] = {false, false, false};
  for (uint8_t i = 0; i < count; ++i) {
    const double v = gains[i].value;
    const char* name = gains[i].name;
    if (name == nullptr || !isfinite(v) || !(v >= 0.0) || !isfinite(static_cast<float>(v))) {
      return Result::Invalid;
    }
    uint8_t k = 0;
    while (k < kGainCount && strcmp(name, kGainNames[k]) != 0) {
      ++k;
    }
    if (k == kGainCount) {
      return Result::Invalid;
    }
    next[k] = static_cast<float>(v);
    named[k] = true;
  }
  // Set_Vel_Gains carries vel_gain and vel_integrator_gain together: never
  // with a value the drive may not have (a placeholder), so naming one needs
  // the other known.
  const bool vel_named = named[1] || named[2];
  if (vel_named && (!(named[1] || known_[1]) || !(named[2] || known_[2]))) {
    return refuse(Result::Invalid,
                  "vel_gain and vel_integrator_gain go in one CAN frame: give both, or set "
                  "gains_known");
  }
  for (uint8_t k = 0; k < kGainCount; ++k) {
    gains_[k] = next[k];
    known_[k] = known_[k] || named[k];
  }
  // Every frame whose values are all known goes out (one SET_GAINS: one
  // Set_Pos_Gain and one Set_Vel_Gains); an unknown one is left alone.
  pos_gain_pending_ = known_[0];
  vel_gains_pending_ = known_[1] && known_[2];
  sendGains();  // the trajectory, the target and any latched fault are untouched
  return Result::Ok;
}

void ODriveChannel::sendGains() {
  if (pos_gain_pending_) {
    pos_gain_pending_ = !send(cs::setPosGain(node_, gains_[0]));
  }
  if (vel_gains_pending_) {
    vel_gains_pending_ = !send(cs::setVelGains(node_, cs::VelGains{gains_[1], gains_[2]}));
  }
}

// ---- motion ----------------------------------------------------------------------------

Result ODriveChannel::refuse(Result r, const char* why) {
  snprintf(refusal_, sizeof(refusal_), "%s", why);
  return r;
}

Result ODriveChannel::checkEnable() {
  refusal_[0] = '\0';
  if (fault_ != Fault::None) {
    return Result::Faulted;
  }
  if (!(config_.current_limit > 0.0f) || !isfinite(config_.current_limit)) {
    // Set_Limits would write it over the drive's own: refuse until it's set.
    return refuse(Result::Config,
                  "current limit not set: set kCurrentLimitA in board_config.h (at most "
                  "odrivetool's)");
  }
  if (bus_ == nullptr || !bus_->can().healthy()) {
    raiseFault(Fault::Driver);
    return refuse(Result::Faulted, "the CAN bus is down");
  }
  if (!online()) {
    // SAFETY.md rule 1: nothing for a drive that may be unpowered (its
    // CLOSED_LOOP would wait in the queue and reach it at power-up).
    raiseFault(Fault::Driver);
    snprintf(refusal_, sizeof(refusal_), "the ODrive (node %u) isn't answering: no heartbeat for %u ms",
             static_cast<unsigned>(node_), static_cast<unsigned>(config_.heartbeat_timeout_ms));
    return Result::Faulted;
  }
  if (hb_error_ != 0) {
    if (clear_sent_) {
      return refuse(Result::NotEnabled,
                    "the ODrive hasn't confirmed Clear_Errors yet: ENABLE again in 0.1 s");
    }
    raiseFault(Fault::Driver);
    snprintf(refusal_, sizeof(refusal_), "the ODrive (node %u) reports axis error 0x%lX",
             static_cast<unsigned>(node_), static_cast<unsigned long>(hb_error_));
    return Result::Faulted;
  }
  return Result::Ok;
}

Result ODriveChannel::enable() {
  if (enabled_ && fault_ == Fault::None) {
    traj_.hold();  // an enabled channel stops its motion (as Channel)
    needs_enable_ = false;
    return Result::Ok;
  }
  const Result check = checkEnable();
  if (check != Result::Ok) {
    return check;
  }
  if (!enabled_) {
    measure();
    traj_.reset(pos_);
    hold_turns_ = toTurns(pos_);
    since_enable_us_ = 0;
    idle_pending_ = false;
    enabled_ = true;
    phase_ = Phase::Hold;
    setpoint_pending_ = false;
    setpoint_timer_.wait_us = static_cast<int32_t>(ms(config_.setpoint_period_ms));
    enable_step_ = 0;
    sendEnable();
  }
  traj_.hold();  // an enabled channel stops its motion (as Channel)
  needs_enable_ = false;
  return Result::Ok;
}

bool ODriveChannel::sendEnable() {
  // In this order, each only after the one before it is queued (the frames
  // reach the drive in the order they were queued: ICanBus's back ends keep
  // it). Velocity 0, then the position to hold, then the mode (never a
  // position loop on a stale input), the drive's own limits, closed loop.
  const float vel_limit = static_cast<float>(limits_.vel) * config_.vel_limit_margin / kTwoPi;
  while (enable_step_ < kEnableSteps) {
    CanFrame f;
    switch (enable_step_) {
      case 0:
        f = cs::setInputVel(node_, cs::InputVel{0.0f, 0.0f});
        break;
      case 1:
        f = cs::setInputPos(node_, cs::InputPos{hold_turns_, 0.0f, 0.0f});
        break;
      case 2:
        f = cs::setControllerMode(node_, cs::ControlMode::PositionControl,
                                  cs::InputMode::Passthrough);
        break;
      case 3:
        f = cs::setLimits(node_, cs::DriveLimits{vel_limit, config_.current_limit});
        break;
      default:
        f = cs::setAxisState(node_, cs::AxisState::ClosedLoopControl);
        break;
    }
    if (!send(f)) {
      return false;  // the queue is full: on from here next tick
    }
    ++enable_step_;
  }
  return true;
}

Result ODriveChannel::setPosition(double pos, double vel_max) {
  if (fault_ != Fault::None) {
    return Result::Faulted;
  }
  if (!canMove()) {
    return Result::NotEnabled;
  }
  if (!isfinite(pos) || isnan(vel_max) || !(vel_max > 0.0)) {
    return Result::Invalid;
  }
  if (pos < limits_.min || pos > limits_.max) {  // in double, before narrowing (as Channel)
    return Result::Limit;
  }
  float cap = static_cast<float>(vel_max);
  if (!(cap > 0.0f)) {
    cap = FLT_MIN;
  }
  traj_.moveTo(static_cast<float>(pos), cap);
  return Result::Ok;
}

Result ODriveChannel::setVelocity(double vel) {
  if (fault_ != Fault::None) {
    return Result::Faulted;
  }
  if (!canMove()) {
    return Result::NotEnabled;
  }
  if (!isfinite(vel)) {
    return Result::Invalid;
  }
  if (fabs(vel) > limits_.vel) {
    return Result::Limit;
  }
  traj_.runAt(static_cast<float>(vel));
  return Result::Ok;
}

void ODriveChannel::stop(StopMode mode) {
  if (mode == StopMode::Disable) {
    enabled_ = false;
    phase_ = Phase::Off;
    enable_step_ = kEnableSteps;
    setpoint_pending_ = false;
    sendIdle();  // now, not at the next tick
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

Result ODriveChannel::setZero(float pos) {
  if (!isfinite(pos)) {
    return Result::Invalid;
  }
  measure();
  const float shift = pos - pos_;
  offset_ += shift;
  pos_ += shift;
#if ROBOSIM_DUAL_ENCODER
  if (use2_) {  // the joint encoder reads `pos` too
    offset2_ += pos - pos2_;
    pos2_ = pos;
  }
#endif
  traj_.shift(shift);  // the ODrive's own position (hold_turns_) doesn't change
  homed_ = true;
  return Result::Ok;
}

// ---- faults ----------------------------------------------------------------------------

void ODriveChannel::raiseFault(Fault code) {
  if (code == Fault::None) {
    return;
  }
  latch(code);
  doFaultAction(code);
}

void ODriveChannel::clearFault() {
  if (fault_ != Fault::None || hb_error_ != 0) {
    if (send(cs::clearErrors(node_))) {  // the ODrive's own latched error too
      clear_sent_ = true;
      hb_since_clear_ = 0;
    }
  }
  if (fault_ != Fault::None) {
    fault_ = Fault::None;
    fault_new_ = false;
    needs_enable_ = true;
  }
}

bool ODriveChannel::takeNewFault(Fault& code) {
  if (!fault_new_) {
    return false;
  }
  fault_new_ = false;
  code = fault_;
  return true;
}

void ODriveChannel::latch(Fault code) {
  if (fault_ == Fault::None) {
    fault_ = code;
    fault_new_ = true;
  }
}

void ODriveChannel::doFaultAction(Fault code) {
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

// ---- the control tick --------------------------------------------------------------------

void ODriveChannel::update(float dt) {
  if (!(dt > 0.0f)) {
    return;
  }
  if (bus_ == nullptr) {
    return;  // begin() failed: never enabled
  }
  bus_->service();  // frames are stamped with the clock before this tick
  const long rounded = lround(dt * 1e6f);
  const uint32_t step_us = rounded < 1 ? 1u : static_cast<uint32_t>(rounded);
  grow(since_heartbeat_us_, step_us);
  grow(since_estimate_us_, step_us);
  grow(since_enable_us_, step_us);

#if ROBOSIM_DUAL_ENCODER
  if (encoder2_ != nullptr) encoder2_->update(dt);
#endif
  measure();
  checkDrive();
#if ROBOSIM_DUAL_ENCODER
  if (use2_ && !encoder2_->healthy()) raiseFault(Fault::Encoder);
#endif

  if (enabled_) {
    traj_.step(dt, loop_.vel, loop_.acc);
    // As Channel, on the measured state; and on the setpoint too, since the
    // reading is up to a feedback period old: driving out of [min, max] or
    // faster than 1.2 × vel → LIMIT (decel); too far behind → FOLLOWING_ERROR.
    const float sp = traj_.position();
    const float sp_vel = traj_.velocity();
    const bool outside = ((pos_ > loop_.max || sp > loop_.max) && sp_vel > 0.0f) ||
                         ((pos_ < loop_.min || sp < loop_.min) && sp_vel < 0.0f);
    const bool overspeed = fabs(vel_) > kOverspeedFactor * loop_.vel;
    if (outside || overspeed) {
      raiseFault(Fault::Limit);
    } else if (fabs(sp - pos_) > config_.following_error_limit) {
      raiseFault(Fault::FollowingError);
    }
  }

  if (enabled_) {
    command(step_us, dt);
  } else {
    traj_.reset(pos_);
    keepIdle();
  }
  if (pos_gain_pending_ || vel_gains_pending_) {
    sendGains();
  }
  requestFeedback(step_us);
}

void ODriveChannel::measure() {
#if ROBOSIM_DUAL_ENCODER
  if (use2_) pos2_ = encoder2_->position() * scale2_ + offset2_;
#endif
  if (!est_seen_) {
    pos_ = offset_;
    vel_ = 0.0f;
    return;
  }
  const uint32_t limit_us = kMaxExtrapolationMs * 1000u;
  const uint32_t age_us = since_estimate_us_ < limit_us ? since_estimate_us_ : limit_us;
  const float turns = est_turns_ + est_vel_turns_ * (static_cast<float>(age_us) * 1e-6f);
  vel_ = est_vel_turns_ * kTwoPi;
  pos_ = turns * kTwoPi + offset_;
}

void ODriveChannel::checkDrive() {
  if (!bus_->can().healthy() && (enabled_ || fault_ == Fault::None)) {
    raiseFault(Fault::Driver);  // bus off, or the controller never started
  }
  const uint32_t timeout_us = ms(config_.heartbeat_timeout_ms);
  if (restart_) {
    restart_ = false;
    onRestart();
  }
  if (hb_new_) {
    hb_new_ = false;
    if (clear_sent_ && hb_error_ != 0 && hb_since_clear_ < 255 && ++hb_since_clear_ >= 2) {
      // The first heartbeat may predate the Clear_Errors; the second still
      // carries an error: it didn't clear (ENABLE then reports it as DRIVER).
      clear_sent_ = false;
    }
    if (hb_error_ != 0) {
      // Latched while enabled; while disabled only a new error is (a stale
      // heartbeat sent before a Clear_Errors mustn't latch it again).
      if (enabled_ || hb_error_ != reported_error_) {
        reported_error_ = hb_error_;
        raiseFault(Fault::Driver);
      }
    } else {
      if (reported_error_ != 0 && !clear_sent_) {
        onRestart();  // the error went away without a Clear_Errors: a reboot
      }
      reported_error_ = 0;
      clear_sent_ = false;
    }
    if (enabled_ && hb_state_ != cs::AxisState::ClosedLoopControl &&
        since_enable_us_ > timeout_us) {
      raiseFault(Fault::Driver);  // never got to closed loop, or left it
    }
    if (!enabled_ && hb_state_ == cs::AxisState::ClosedLoopControl) {
      idle_pending_ = true;  // disabled, but the axis still runs: IDLE again
    }
  }
  if (enabled_ && (since_heartbeat_us_ > timeout_us || since_estimate_us_ > timeout_us)) {
    raiseFault(Fault::Driver);  // the drive stopped answering
  }
}

void ODriveChannel::onRestart() {
  // The drive's encoder count started over (SAFETY.md rule 8), and its gains
  // are its saved ones again.
  ++restarts_;
  reported_error_ = 0;
  homed_ = false;
  offset_ = 0.0f;
  gains_[0] = config_.pos_gain;
  gains_[1] = config_.vel_gain;
  gains_[2] = config_.vel_integrator_gain;
  for (bool& k : known_) {
    k = config_.gains_known;
  }
  raiseFault(Fault::Driver);
  measure();
  traj_.reset(pos_);
}

void ODriveChannel::keepIdle() {
  if (idle_pending_) {
    sendIdle();
  }
}

bool ODriveChannel::trajectoryMoving() const {
  if (traj_.velocity() != 0.0f) {
    return true;
  }
  switch (traj_.mode()) {
    case TrajectoryMode::Position:
      return traj_.position() != traj_.target();
    case TrajectoryMode::Velocity:
      return traj_.targetVelocity() != 0.0f;
    case TrajectoryMode::Hold:
    case TrajectoryMode::Decel:
      break;
  }
  return false;
}

void ODriveChannel::command(uint32_t step_us, float dt) {
  if (enable_step_ < kEnableSteps && !sendEnable()) {
    return;
  }
  const Phase was = phase_;
  phase_ = trajectoryMoving() ? Phase::Stream : Phase::Hold;
  const uint16_t period_ms =
      phase_ == Phase::Stream ? config_.stream_period_ms : config_.setpoint_period_ms;
  bool due = setpoint_timer_.due(step_us, ms(period_ms));
  if (phase_ != was) {
    // A move starts or ends: the new input now, not up to a period later
    // (at the end, the drive would otherwise hold a point short of the target).
    due = true;
  }
  if (due || setpoint_pending_) {
    setpoint_pending_ = !sendSetpoint(step_us, dt);  // refused: again next tick
  }
}

bool ODriveChannel::sendSetpoint(uint32_t step_us, float dt) {
  // The trajectory stream_lead_ms ahead (a copy, stepped forward): the input
  // position then stays put for a setpoint period around where the motor
  // is, and vel_ff carries the motion in between.
  uint32_t lead = ms(config_.stream_lead_ms) / step_us;
  if (lead > kMaxLookaheadSteps) lead = kMaxLookaheadSteps;
  Trajectory ahead = traj_;
  for (uint32_t i = 0; i < lead; ++i) {
    ahead.step(dt, loop_.vel, loop_.acc);
  }
  return send(cs::setInputPos(
      node_, cs::InputPos{toTurns(ahead.position()), ahead.velocity() / kTwoPi, 0.0f}));
}

void ODriveChannel::requestFeedback(uint32_t step_us) {
  const uint32_t period = ms(config_.feedback_period_ms);
  if (feedback_timer_.due(step_us, period)) {
    // An ODrive with a cyclic encoder message (<axis>.config.can.encoder_msg_rate_ms
    // in 0.6, encoder_rate_ms in 0.5) sends the estimates unasked: no request
    // then, while they keep coming at least every two periods.
    if (est_cyclic_ && since_estimate_us_ > 2 * period) {
      est_cyclic_ = false;
    }
    if (!est_cyclic_ && send(cs::request(node_, cs::Cmd::GetEncoderEstimates))) {
      est_requested_ = true;
    }
  }
  if (current_timer_.due(step_us, ms(config_.current_period_ms))) {
    send(cs::request(node_, cs::Cmd::GetIq));
  }
}

bool ODriveChannel::send(const CanFrame& frame) {
  return bus_ != nullptr && bus_->can().send(frame);
}

bool ODriveChannel::sendIdleFrame() {
  // Ahead of the queue: other nodes' frames may wait there (ours were just dropped).
  return bus_ != nullptr && bus_->can().sendFirst(cs::setAxisState(node_, cs::AxisState::Idle));
}

void ODriveChannel::sendIdle() {
  if (bus_ != nullptr &&
      bus_->can().dropPending(0x1FFFFFE0u, static_cast<uint32_t>(node_) << 5) > 0) {
    // Whatever was dropped: the gains go again (harmless), a request is new.
    pos_gain_pending_ = known_[0];
    vel_gains_pending_ = known_[1] && known_[2];
    est_requested_ = false;
    idle_pending_ = !sendIdleFrame();
    if (clear_sent_ && !send(cs::clearErrors(node_))) {
      clear_sent_ = false;  // a dropped Clear_Errors goes again (idempotent), or isn't pending
    }
    return;
  }
  idle_pending_ = !sendIdleFrame();
}

// ---- frames from the ODrive ----------------------------------------------------------------

void ODriveChannel::onFrame(const CanFrame& frame) {
  switch (static_cast<cs::Cmd>(cs::cmdOf(frame.id))) {
    case cs::Cmd::Heartbeat: {
      cs::Heartbeat hb;
      if (cs::decode(frame, &hb)) {
        if (hb_seen_ && since_heartbeat_us_ > ms(config_.heartbeat_timeout_ms)) {
          restart_ = true;  // back after a silence: assume it rebooted
        }
        hb_seen_ = true;
        hb_new_ = true;
        hb_error_ = hb.axis_error;
        hb_state_ = hb.state;
        since_heartbeat_us_ = 0;
      }
      break;
    }
    case cs::Cmd::GetEncoderEstimates: {
      cs::EncoderEstimates est;
      if (cs::decode(frame, &est) && isfinite(est.pos) && isfinite(est.vel)) {
        est_seen_ = true;
        if (!est_requested_) {
          est_cyclic_ = true;
        }
        est_requested_ = false;
        est_turns_ = est.pos;
        est_vel_turns_ = est.vel;
        since_estimate_us_ = 0;
      }
      break;
    }
    case cs::Cmd::GetIq: {
      cs::Iq iq;
      if (cs::decode(frame, &iq) && isfinite(iq.measured)) {
        iq_ = iq.measured;
      }
      break;
    }
    default:
      break;  // echoes of commands, Get_Vbus_Voltage, …: not used
  }
}

// ---- telemetry ----------------------------------------------------------------------------

float ODriveChannel::telemetry(Signal signal) const {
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
      break;  // the ODrive doesn't report its output as a fraction: not listed
    case Signal::Position2:
#if ROBOSIM_DUAL_ENCODER
      return position2();
#else
      return position();
#endif
  }
  return 0.0f;
}

}  // namespace robosim
