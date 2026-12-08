#include "Platform.h"

// Empty on the boards the simple API doesn't run on (Platform.h).
#if ROBOSIM_EASY_PLATFORM

#include "Parts.h"

#include <string.h>

#include "../channel/Channel.h"
#include "../protocol/json_scan.h"

namespace robosim {
namespace easy {
namespace detail {

namespace {

namespace json = protocol::json;

const char* const kStepperClosedLoopName[] = {"stepper_closed_loop"};
const char* const kStepperOpenLoopName[] = {"stepper_open_loop"};
const char* const kDcName[] = {"dc"};
const char* const kQuadratureName[] = {"quadrature"};
const char* const kStepCountName[] = {"step_count"};

const char* const kControl[] = {"position", "velocity"};
const protocol::TelemetryField kTelemetry[] = {
    protocol::TelemetryField::Pos,
    protocol::TelemetryField::Vel,
    protocol::TelemetryField::Err,
    protocol::TelemetryField::Out,
};

/// Calls `member(key, value)` for each member of `object`. An empty text is
/// an empty object. false: not an object, or `member` refused one.
template <typename F>
bool forEachMember(const char* object, F member) {
  const size_t end = strlen(object);
  const size_t start = json::skipSpace(object, 0, end);
  if (start >= end) {
    return true;
  }
  if (object[start] != '{') {
    return false;
  }
  json::MemberReader members(object, start, end);
  while (members.next()) {
    if (!member(members.key(), members.value())) {
      return false;
    }
  }
  return true;
}

/// "type": null, or the one string this driver is.
bool typeIs(const char* object, size_t value, const char* type) {
  const json::Kind kind = json::kindAt(object, value);
  return kind == json::Kind::Null ||
         (kind == json::Kind::String && json::stringIs(object, value, type));
}

/// An integer in [lo, hi].
bool intIn(const char* object, size_t value, int64_t lo, int64_t hi, uint32_t* out) {
  int64_t v = 0;
  if (json::kindAt(object, value) != json::Kind::Int || !json::toInt64(object, value, &v) ||
      v < lo || v > hi) {
    return false;
  }
  *out = static_cast<uint32_t>(v);
  return true;
}

}  // namespace

const PartsKind kStepperClosedLoop = {kStepperClosedLoopName, kQuadratureName, true, true};
const PartsKind kStepperOpenLoop = {kStepperOpenLoopName, kStepCountName, true, false};
const PartsKind kDcQuadrature = {kDcName, kQuadratureName, false, true};

bool parseSettings(const PartsKind& kind, const char* motor, const char* encoder,
                   SettingsRequest* out) {
  SettingsRequest r;
  const bool motor_ok = forEachMember(motor, [&](size_t key, size_t value) {
    if (json::stringIs(motor, key, "type")) {
      return typeIs(motor, value, kind.motor_type[0]);
    }
    if (kind.stepper && json::stringIs(motor, key, "steps_per_rev")) {
      r.has_steps_per_rev = true;
      return intIn(motor, value, 1, kMaxStepsPerRev, &r.steps_per_rev);
    }
    if (kind.stepper && json::stringIs(motor, key, "microsteps")) {
      r.has_microsteps = true;
      return intIn(motor, value, 1, kMaxMicrosteps, &r.microsteps) &&
             (r.microsteps & (r.microsteps - 1)) == 0;  // a power of two
    }
    return false;  // unknown key: a typo must not be ignored
  });
  const bool encoder_ok = forEachMember(encoder, [&](size_t key, size_t value) {
    if (json::stringIs(encoder, key, "type")) {
      return typeIs(encoder, value, kind.encoder_type[0]);
    }
    if (kind.cpr && json::stringIs(encoder, key, "cpr")) {
      r.has_cpr = true;
      return intIn(encoder, value, 1, kMaxCpr, &r.cpr);
    }
    return false;  // unknown key
  });
  if (!motor_ok || !encoder_ok) {
    return false;
  }
  *out = r;
  return true;
}

namespace {

/// true when the first `n` pins hold the same pin twice (-1 = unused, ignored).
bool repeats(const int* pins, size_t n) {
  for (size_t i = 0; i < n; ++i) {
    for (size_t j = i + 1; j < n; ++j) {
      if (pins[i] >= 0 && pins[i] == pins[j]) {
        return true;
      }
    }
  }
  return false;
}

const char* checkQuadrature(const Quadrature& e) {
  if (e.a_pin < 0 || e.b_pin < 0) {
    return "Quadrature: pins A and B are needed";
  }
  if (e.cpr == 0 || e.cpr > kMaxCpr) {
    return "Quadrature: counts per turn must be 1 to 16777216";
  }
  return nullptr;
}

}  // namespace

const char* checkStepDir(const StepDir& d, const Quadrature* encoder) {
  if (d.step_pin < 0 || d.dir_pin < 0) {
    return "StepDir: STEP and DIR pins are needed";
  }
  if (d.steps_per_rev_ == 0 || d.steps_per_rev_ > kMaxStepsPerRev) {
    return "StepDir: stepsPerRev must be 1 to 100000";
  }
  if (d.microsteps_ == 0 || d.microsteps_ > kMaxMicrosteps ||
      (d.microsteps_ & (d.microsteps_ - 1)) != 0) {
    return "StepDir: microsteps must be 1, 2, 4 ... 256";
  }
  if (d.max_step_rate_ == 0) {
    return "StepDir: maxStepRate must be above 0";
  }
  if (encoder != nullptr) {
    const char* e = checkQuadrature(*encoder);
    if (e != nullptr) {
      return e;
    }
  }
  const int pins[] = {d.step_pin, d.dir_pin, d.enable_pin, encoder ? encoder->a_pin : -1,
                      encoder ? encoder->b_pin : -1};
  return repeats(pins, sizeof(pins) / sizeof(pins[0])) ? "the same pin is used twice" : nullptr;
}

const char* checkPwmHBridge(const PwmHBridge& d, const Quadrature& encoder) {
  if (d.pwm_pin < 0 || d.dir_pin < 0) {
    return "PwmHBridge: PWM and DIR (IN1) pins are needed";
  }
  if (!(d.deadband_ >= 0.0f && d.deadband_ <= 0.5f)) {
    return "PwmHBridge: deadband must be 0 to 0.5";
  }
  const char* e = checkQuadrature(encoder);
  if (e != nullptr) {
    return e;
  }
  const int pins[] = {d.pwm_pin, d.dir_pin, d.in2_pin, d.enable_pin, encoder.a_pin, encoder.b_pin};
  return repeats(pins, sizeof(pins) / sizeof(pins[0])) ? "the same pin is used twice" : nullptr;
}

bool JointParts::configure(const char* motor, const char* encoder) {
  const PartsKind* k = kind();
  if (k == nullptr) {
    return false;
  }
  SettingsRequest r;
  if (!parseSettings(*k, motor, encoder, &r) || channel().state().enabled) {
    return false;
  }
  return apply(r);
}

ChannelInfo JointParts::pidInfo(const PartsKind& k) {
  ChannelInfo info;
  info.motor = {k.motor_type, 1};
  info.encoder = {k.encoder_type, 1};
  info.control = {kControl, 2};
  info.telemetry = kTelemetry;
  info.telemetry_count = sizeof(kTelemetry) / sizeof(kTelemetry[0]);
  info.max_rate_hz = 1000;
  info.settings = this;
  info.gains = {Channel::kGainNames, Channel::kGainCount};
  return info;
}

}  // namespace detail
}  // namespace easy
}  // namespace robosim

#endif  // ROBOSIM_EASY_PLATFORM
