// The native builds compile every library source: this file is empty there.
#if defined(ARDUINO)

#include "DcQuadratureSettings.h"

#include <string.h>

#include "../../protocol/json_scan.h"

namespace robosim {
namespace arduino {

namespace {

namespace json = protocol::json;

const char* const kMotorTypes[] = {DcQuadratureSettings::kMotorType};
const char* const kEncoderTypes[] = {DcQuadratureSettings::kEncoderType};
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

bool DcQuadratureSettings::configure(const char* motor, const char* encoder) {
  uint32_t cpr = encoder_.cpr();

  // Read and check everything first: a refusal changes nothing.
  const bool motor_ok = forEachMember(motor, [&](size_t key, size_t value) {
    if (json::stringIs(motor, key, "type")) {
      return typeIs(motor, value, kMotorType);
    }
    return false;  // unknown key: the DC motor's settings are the board's
  });
  const bool encoder_ok = forEachMember(encoder, [&](size_t key, size_t value) {
    if (json::stringIs(encoder, key, "type")) {
      return typeIs(encoder, value, kEncoderType);
    }
    if (json::stringIs(encoder, key, "cpr")) {
      return intIn(encoder, value, 1, InterruptQuadratureEncoder::kMaxCpr, &cpr);
    }
    return false;  // unknown key
  });
  if (!motor_ok || !encoder_ok || motor_.enabled()) {
    return false;
  }
  return encoder_.setCpr(cpr);
}

ChannelInfo DcQuadratureSettings::channelInfo(uint32_t control_hz) {
  ChannelInfo info;
  info.motor = {kMotorTypes, 1};
  info.encoder = {kEncoderTypes, 1};
  info.control = {kControl, 2};
  info.telemetry = kTelemetry;
  info.telemetry_count = sizeof(kTelemetry) / sizeof(kTelemetry[0]);
  info.max_rate_hz = control_hz;
  info.settings = this;
  return info;
}

}  // namespace arduino
}  // namespace robosim

#endif  // ARDUINO
