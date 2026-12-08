// The native builds compile every library source: this file is empty there.
#if defined(ARDUINO_ARCH_RP2040)

#include "ClosedLoopStepperSettings.h"

#include <string.h>

#include "../../protocol/json_scan.h"

namespace robosim {
namespace rp2040 {

namespace {

namespace json = protocol::json;

const char* const kMotorTypes[] = {"stepper_closed_loop"};
const char* const kEncoderTypes[] = {"quadrature"};
const char* const kControl[] = {"position", "velocity"};
const protocol::TelemetryField kTelemetry[] = {
    protocol::TelemetryField::Pos,
    protocol::TelemetryField::Vel,
    protocol::TelemetryField::Err,
    protocol::TelemetryField::Out,
};

/// Calls `member(key, value)` for each member of `object` (positions in the
/// text). An empty text is an empty object. false: not an object, or
/// `member` refused one.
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

bool ClosedLoopStepperSettings::configure(const char* motor, const char* encoder) {
  uint32_t steps_per_rev = motor_.stepsPerRev();
  uint32_t microsteps = motor_.microsteps();
  uint32_t cpr = encoder_.cpr();

  // Read and check everything first: a refusal changes nothing.
  const bool motor_ok = forEachMember(motor, [&](size_t key, size_t value) {
    if (json::stringIs(motor, key, "type")) {
      return typeIs(motor, value, kMotorTypes[0]);
    }
    if (json::stringIs(motor, key, "steps_per_rev")) {
      return intIn(motor, value, 1, kMaxStepsPerRev, &steps_per_rev);
    }
    if (json::stringIs(motor, key, "microsteps")) {
      return intIn(motor, value, 1, kMaxMicrosteps, &microsteps) &&
             (microsteps & (microsteps - 1)) == 0;  // a power of two
    }
    return false;  // unknown key
  });
  const bool encoder_ok = forEachMember(encoder, [&](size_t key, size_t value) {
    if (json::stringIs(encoder, key, "type")) {
      return typeIs(encoder, value, kEncoderTypes[0]);
    }
    if (json::stringIs(encoder, key, "cpr")) {
      return intIn(encoder, value, 1, kMaxCpr, &cpr);
    }
    return false;  // unknown key
  });
  if (!motor_ok || !encoder_ok || motor_.enabled()) {
    return false;
  }
  return motor_.setResolution(steps_per_rev, microsteps) && encoder_.setCpr(cpr);
}

ChannelInfo ClosedLoopStepperSettings::channelInfo() {
  ChannelInfo info;
  info.motor = {kMotorTypes, 1};
  info.encoder = {kEncoderTypes, 1};
  info.control = {kControl, 2};
  info.telemetry = kTelemetry;
  info.telemetry_count = sizeof(kTelemetry) / sizeof(kTelemetry[0]);
  info.max_rate_hz = 1000;
  info.settings = this;
  return info;
}

}  // namespace rp2040
}  // namespace robosim

#endif  // ARDUINO_ARCH_RP2040
