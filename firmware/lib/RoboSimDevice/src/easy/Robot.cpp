#include "Platform.h"

// Empty on the boards the simple API doesn't run on (Platform.h).
#if ROBOSIM_EASY_PLATFORM

#include "Robot.h"

#include <new>
#include <stdio.h>
#include <string.h>

namespace robosim {
namespace easy {

namespace {

constexpr const char* kDeviceName = "robosim-easy";
constexpr const char* kFirmwareVersion = "0.1.0";  // library.json, library.properties
constexpr uint64_t kTickUs = 1000;                  // the control rate: 1 kHz
constexpr float kTickS = 0.001f;
constexpr int kMaxCatchUpTicks = 100;  // after a stall, don't replay more than 100 ms
/// The longest the robot holds back host messages after starting, for the
/// drives to be heard (an ODrive sends a heartbeat every 100 ms): two of its
/// periods and a margin, as the esp32_odrive app. update() never blocks.
constexpr uint64_t kWarmupUs = 250000;

void tickThunk(void* arg, float dt) { static_cast<Robot*>(arg)->controlTick(dt); }

/// The destructor of an object built with placement new.
template <typename T>
void destroy(T* p) {
  p->~T();
}

}  // namespace

// ---- Joint ------------------------------------------------------------------------

float Joint::position() const { return parts_ ? robot_->sample(parts_, Signal::Position) : 0.0f; }

float Joint::positionDegrees() const { return position() * (360.0f / kTwoPi); }

float Joint::velocity() const { return parts_ ? robot_->sample(parts_, Signal::Velocity) : 0.0f; }

bool Joint::enabled() const { return parts_ ? robot_->stateOf(parts_).enabled : false; }

const char* Joint::fault() const {
  if (parts_ == nullptr) {
    return "";
  }
  const char* code = faultCode(robot_->stateOf(parts_).fault);
  return code ? code : "";
}

// ---- Robot: setup -------------------------------------------------------------------

Robot::Robot() : device_(kDeviceName, detail::kBoardName, kFirmwareVersion) {
  for (size_t i = 0; i < kMaxJoints; ++i) {
    joints_[i].robot_ = this;
    joints_[i].index_ = i;
  }
  none_.robot_ = this;
}

Robot::~Robot() {
  for (size_t i = 0; i < count_; ++i) {
    destroy(joints_[i].parts_);
  }
  for (size_t i = 0; i < bus_count_; ++i) {
    destroy(buses_[i]);
  }
  if (builtin_ != nullptr) {
    destroy(builtin_);
  }
}

bool Robot::addJoint(const char* name, const StepDir& driver) {
  if (!admit(name)) {
    return false;
  }
  const char* error = nullptr;
  detail::JointParts* parts =
      detail::buildStepDir(joint_mem_[count_].bytes, driver, nullptr, &error);
  return added(name, parts, error);
}

bool Robot::addJoint(const char* name, const StepDir& driver, const Quadrature& encoder) {
  if (!admit(name)) {
    return false;
  }
  const char* error = nullptr;
  detail::JointParts* parts =
      detail::buildStepDir(joint_mem_[count_].bytes, driver, &encoder, &error);
  return added(name, parts, error);
}

bool Robot::addJoint(const char* name, const PwmHBridge& driver, const Quadrature& encoder) {
  if (!admit(name)) {
    return false;
  }
  const char* error = nullptr;
  detail::JointParts* parts =
      detail::buildPwmHBridge(joint_mem_[count_].bytes, driver, encoder, &error);
  return added(name, parts, error);
}

bool Robot::addJoint(const char* name, const ODrive& driver) {
  if (!admit(name)) {
    return false;
  }
  const char* error = nullptr;
  detail::CanBusParts* bus = busFor(driver.bus, &error);
  detail::JointParts* parts =
      bus ? detail::buildODrive(joint_mem_[count_].bytes, *bus, driver, &error) : nullptr;
  return added(name, parts, error);
}

bool Robot::admit(const char* name) {
  if (started_) {
    fail("addJoint() after the robot started: call it in setup()", name);
    return false;
  }
  if (name == nullptr || name[0] == '\0') {
    fail("addJoint() needs a name, e.g. addJoint(\"base\", ...)");
    return false;
  }
  for (size_t i = 0; i < count_; ++i) {
    if (strcmp(joints_[i].name_, name) == 0) {
      fail("two joints with this name", name);
      return false;
    }
  }
  if (count_ >= kMaxJoints) {
    fail("too many joints (ROBOSIM_MAX_CHANNELS)", name);
    return false;
  }
  return true;
}

bool Robot::added(const char* name, detail::JointParts* parts, const char* error) {
  if (parts == nullptr) {
    fail(error ? error : "the driver couldn't be built", name);
    return false;
  }
  joints_[count_].name_ = name;
  joints_[count_].parts_ = parts;
  ++count_;
  return true;
}

detail::CanBusParts* Robot::busFor(const CanBus& d, const char** error) {
  for (size_t i = 0; i < bus_count_; ++i) {
    if (bus_desc_[i] == d) {
      return buses_[i];
    }
  }
  if (bus_count_ >= sizes::kMaxCanBuses) {
    *error = "too many CAN buses (ROBOSIM_EASY_MAX_CAN_BUSES)";
    return nullptr;
  }
  detail::CanBusParts* bus = detail::buildCanBus(bus_mem_[bus_count_].bytes, d, error);
  if (bus != nullptr) {
    bus_desc_[bus_count_] = d;
    buses_[bus_count_] = bus;
    ++bus_count_;
  }
  return bus;
}

void Robot::setEstopPin(int pin, bool active_high) {
  if (board_ != nullptr) {
    fail("setEstopPin() after begin(): call it first");
    return;
  }
  board_config_.estop_pin = pin;
  board_config_.estop_active_high = active_high;
}

void Robot::setBoard(IBoard& board) {
  if (board_ != nullptr) {
    fail("setBoard() after begin(): call it first");
    return;
  }
  board_ = &board;
}

#if !defined(ARDUINO)
bool Robot::begin(uint32_t baud) {
  (void)baud;
  if (native_link_ == nullptr) {
    fail("the PC build has no Serial: setNativeLink() before begin()");
    return false;
  }
  return begin(*native_link_);
}
#endif

bool Robot::begin(ITransport& link) {
  if (link_ != nullptr) {
    fail("begin() called twice");
    return false;
  }
  link_ = &link;
  if (debug_ == nullptr) {
    debug_ = &link;
  }
  if (board_ == nullptr) {
    builtin_ = new (board_mem_.bytes) detail::BuiltinBoard(board_config_);
    board_ = builtin_;
    if (!detail::beginBoard(*builtin_)) {
      fail("the board didn't start (E-stop pin?)");
    }
  }
  return ok();
}

// ---- Robot: running -------------------------------------------------------------------

void Robot::update() {
  if (!started_) {
    if (ok() && link_ == nullptr) {
      fail("call robot.begin() in setup()");
    } else if (ok() && count_ == 0) {
      fail("no joints: call robot.addJoint() in setup()");
    }
    if (!ok() || !start()) {
      sayError();
      return;
    }
  }
  if (idle_hook_ != nullptr) {
    idle_hook_(*this);
  }
  if (!control_task_) {
    runDueTicks();
  }
  if (warming_up_) {
    if (!jointsReady() && board_->micros() < warmup_until_us_) {
      return;  // the host's bytes wait in the link's buffer
    }
    warming_up_ = false;
  }
  device_.poll();
}

bool Robot::jointsReady() {
  BoardLock lock(*board_);
  for (size_t i = 0; i < count_; ++i) {
    if (!joints_[i].parts_->ready()) {
      return false;
    }
  }
  return true;
}

bool Robot::start() {
  for (size_t i = 0; i < count_; ++i) {
    if (!device_.addChannel(joints_[i].parts_->channel(), joints_[i].parts_->info())) {
      fail("the device refused the channel", joints_[i].name_);
      return false;
    }
  }
  if (!device_.begin(*link_, *board_)) {
    fail("the device didn't start");
    return false;
  }
  started_ = true;
  for (size_t i = 0; i < count_; ++i) {
    // "channel 0 = base (stepper_open_loop)", without printf (no heap, ever).
    const ChannelInfo info = joints_[i].parts_->info();
    const char digit[2] = {static_cast<char>('0' + i), '\0'};  // kMaxJoints <= 7
    const char* parts[] = {"channel ", digit, " = ", joints_[i].name_, " (",
                           info.motor.count ? info.motor.items[0] : "?", ")"};
    say(parts, sizeof(parts) / sizeof(parts[0]));
  }
  say("ready");
  next_tick_us_ = board_->micros() + kTickUs;
  warming_up_ = true;
  warmup_until_us_ = board_->micros() + kWarmupUs;
  control_task_ = builtin_ != nullptr && board_ == builtin_ &&
                  detail::startControlTask(*builtin_, &tickThunk, this);
  return true;
}

void Robot::controlTick(float dt) {
  for (size_t i = 0; i < bus_count_; ++i) {
    buses_[i]->beforeTick(dt);
  }
  for (size_t i = 0; i < count_; ++i) {
    joints_[i].parts_->beforeTick(dt);
  }
  device_.controlTick(dt);
}

void Robot::runDueTicks() {
  const uint64_t t = board_->micros();
  int n = 0;
  while (t >= next_tick_us_ && n < kMaxCatchUpTicks) {
    controlTick(kTickS);
    next_tick_us_ += kTickUs;
    ++n;
  }
  if (t >= next_tick_us_) {
    next_tick_us_ = t + kTickUs;  // too far behind: skip the rest
  }
}

// ---- Robot: reading ---------------------------------------------------------------------

Joint& Robot::joint(int i) {
  return i >= 0 && static_cast<size_t>(i) < count_ ? joints_[i] : none_;
}

Joint& Robot::joint(const char* name) {
  for (size_t i = 0; name != nullptr && i < count_; ++i) {
    if (strcmp(joints_[i].name_, name) == 0) {
      return joints_[i];
    }
  }
  return none_;
}

float Robot::sample(detail::JointParts* parts, Signal s) {
  if (board_ == nullptr) {
    return parts->channel().telemetry(s);
  }
  BoardLock lock(*board_);
  return parts->channel().telemetry(s);
}

ChannelState Robot::stateOf(detail::JointParts* parts) {
  if (board_ == nullptr) {
    return parts->channel().state();
  }
  BoardLock lock(*board_);
  return parts->channel().state();
}

// ---- Robot: messages ----------------------------------------------------------------------

void Robot::fail(const char* what, const char* name) {
  if (!ok()) {
    return;  // keep the first reason: the rest often follows from it
  }
  if (name != nullptr && name[0] != '\0') {
    snprintf(error_, sizeof(error_), "joint \"%s\": %s", name, what);
  } else {
    snprintf(error_, sizeof(error_), "%s", what);
  }
}

void Robot::say(const char* text) { say(&text, 1); }

void Robot::say(const char* const* parts, size_t n) {
  if (debug_ == nullptr) {
    return;
  }
  // One write per line, so a debug line never splits a protocol line.
  char line[160];
  size_t len = 0;
  auto add = [&](const char* text) {
    for (; *text != '\0' && len < sizeof(line) - 1; ++text) {
      line[len++] = *text;
    }
  };
  add("# robosim: ");
  for (size_t i = 0; i < n; ++i) {
    add(parts[i]);
  }
  line[len++] = '\n';
  debug_->write(reinterpret_cast<const uint8_t*>(line), len);
}

void Robot::sayError() {
  if (debug_ == nullptr || board_ == nullptr) {
    return;
  }
  const uint64_t t = board_->micros();
  if (error_said_ && t - error_said_us_ < static_cast<uint64_t>(kErrorRepeatMs) * 1000u) {
    return;
  }
  error_said_ = true;
  error_said_us_ = t;
  const char* parts[] = {"not started: ", error_};
  say(parts, 2);
}

}  // namespace easy
}  // namespace robosim

#endif  // ROBOSIM_EASY_PLATFORM
