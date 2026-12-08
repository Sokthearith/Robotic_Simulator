#include "protocol/decoder.h"

#include <math.h>
#include <string.h>

#include "protocol/crc16.h"

namespace robosim {
namespace protocol {

using json::Kind;
using json::kindAt;
using json::stringIs;

const char* dropReasonName(DropReason reason) {
  switch (reason) {
    case DropReason::Framing:
      return "framing";
    case DropReason::TooLong:
      return "too_long";
    case DropReason::Encoding:
      return "encoding";
    case DropReason::Crc:
      return "crc";
    case DropReason::Json:
      return "json";
    case DropReason::Version:
      return "version";
    case DropReason::UnknownType:
      return "unknown_type";
    case DropReason::Invalid:
      return "invalid";
  }
  return "?";
}

namespace {

// ---- Field readers: pydantic strict mode, as in messages.py ----------------------

bool readChannel(const char* p, size_t v, uint8_t* out) {
  int64_t x = 0;
  if (kindAt(p, v) != Kind::Int || !json::toInt64(p, v, &x) || x < 0 || x > 255) return false;
  *out = static_cast<uint8_t>(x);
  return true;
}

// `ch: Channel | None = None`: null is the same as leaving it out.
bool readOptionalChannel(const char* p, size_t v, OptionalChannel* out) {
  if (kindAt(p, v) == Kind::Null) {
    out->present = false;
    return true;
  }
  out->present = readChannel(p, v, &out->ch);
  return out->present;
}

// `float` (strict, no inf/nan): an int or a float, never a bool or a string.
bool readNumber(const char* p, size_t v, double* out) {
  const Kind kind = kindAt(p, v);
  if (kind != Kind::Int && kind != Kind::Float) return false;
  const double x = json::toDouble(p, v);
  if (!isfinite(x)) return false;  // 1e400, or an integer too big for a double
  // Python reads "-0" as the int 0, which becomes +0.0.
  *out = (kind == Kind::Int && x == 0) ? 0.0 : x;
  return true;
}

bool readBool(const char* p, size_t v, bool* out) {
  const Kind kind = kindAt(p, v);
  if (kind != Kind::True && kind != Kind::False) return false;
  *out = kind == Kind::True;
  return true;
}

bool readStopMode(const char* p, size_t v, StopMode* out) {
  if (kindAt(p, v) != Kind::String) return false;
  static const StopMode kModes[] = {StopMode::Decel, StopMode::Hold, StopMode::Disable};
  for (StopMode mode : kModes) {
    if (stringIs(p, v, stopModeName(mode))) {
      *out = mode;
      return true;
    }
  }
  return false;
}

bool readTelemetryField(const char* p, size_t v, TelemetryField* out) {
  if (kindAt(p, v) != Kind::String) return false;
  static const TelemetryField kFields[] = {TelemetryField::Pos, TelemetryField::Vel,
                                          TelemetryField::Cur, TelemetryField::Err,
                                          TelemetryField::Out};
  for (TelemetryField field : kFields) {
    if (stringIs(p, v, telemetryFieldName(field))) {
      *out = field;
      return true;
    }
  }
  return false;
}

// Calls `field(key, value)` for each member; stops at the first false.
template <typename F>
bool forEachMember(const char* p, size_t object, size_t end, F&& field) {
  json::MemberReader members(p, object, end);
  while (members.next()) {
    if (!field(members.key(), members.value())) return false;
  }
  return true;
}

bool isEnvelope(const char* p, size_t key) {
  return stringIs(p, key, "v") || stringIs(p, key, "s") || stringIs(p, key, "t");
}

bool readLimits(const char* p, size_t object, size_t end, JointLimits* out) {
  if (kindAt(p, object) != Kind::Object) return false;
  bool has_min = false, has_max = false, has_vel = false, has_acc = false;
  const bool ok = forEachMember(p, object, end, [&](size_t k, size_t v) {
    if (stringIs(p, k, "min")) return has_min = readNumber(p, v, &out->min);
    if (stringIs(p, k, "max")) return has_max = readNumber(p, v, &out->max);
    if (stringIs(p, k, "vel")) return has_vel = readNumber(p, v, &out->vel) && out->vel > 0;
    if (stringIs(p, k, "acc")) return has_acc = readNumber(p, v, &out->acc) && out->acc > 0;
    return false;  // extra="forbid"
  });
  return ok && has_min && has_max && has_vel && has_acc && out->min < out->max;
}

bool readPid(const char* p, size_t object, size_t end, PidGains* out) {
  if (kindAt(p, object) != Kind::Object) return false;
  bool has_kp = false, has_ki = false, has_kd = false;
  const bool ok = forEachMember(p, object, end, [&](size_t k, size_t v) {
    if (stringIs(p, k, "kp")) return has_kp = readNumber(p, v, &out->kp) && out->kp >= 0;
    if (stringIs(p, k, "ki")) return has_ki = readNumber(p, v, &out->ki) && out->ki >= 0;
    if (stringIs(p, k, "kd")) return has_kd = readNumber(p, v, &out->kd) && out->kd >= 0;
    if (stringIs(p, k, "i_max")) {
      if (kindAt(p, v) == Kind::Null) return true;
      return out->has_i_max = readNumber(p, v, &out->i_max) && out->i_max >= 0;
    }
    return false;
  });
  return ok && has_kp && has_ki && has_kd;
}

// SET_GAINS "gains": `dict[str, float]` with every value >= 0, at least one.
bool readGains(const char* p, size_t object, size_t end, SetGainsMessage* out) {
  if (kindAt(p, object) != Kind::Object) return false;
  const bool ok = forEachMember(p, object, end, [&](size_t k, size_t v) {
    double value = 0.0;
    if (!readNumber(p, v, &value) || !(value >= 0)) return false;
    if (out->total == 0xFF) return false;  // can't happen in 512 bytes
    if (out->count < kMaxGains) {
      GainEntry& g = out->gains[out->count++];
      // One byte more than kept tells a cut name from one of exactly kMaxGainName.
      char name[kMaxGainName + 2];
      const size_t n = json::stringToUtf8(p, k, name, sizeof(name));
      g.cut = n > kMaxGainName;
      g.name_len = static_cast<uint8_t>(g.cut ? kMaxGainName : n);
      memcpy(g.name, name, g.name_len);
      g.name[g.name_len] = '\0';
      g.value = value;
    }
    ++out->total;
    return true;
  });
  return ok && out->total >= 1;
}

// Copies the object at v into the settings buffer of a CONFIGURE_JOINT.
bool copySettings(const char* p, size_t v, size_t end, ConfigureJointMessage* m, size_t* used,
                  uint16_t* offset, uint16_t* length) {
  if (kindAt(p, v) != Kind::Object) return false;  // dict[str, Any]
  const size_t n = json::valueEnd(p, v, end) - v;
  if (*used + n + 1 > sizeof(m->settings)) return false;  // can't happen in 512 bytes
  memcpy(m->settings + *used, p + v, n);
  m->settings[*used + n] = '\0';
  *offset = static_cast<uint16_t>(*used);
  *length = static_cast<uint16_t>(n);
  *used += n + 1;
  return true;
}

}  // namespace

Json0Decoder::Json0Decoder() {
  memset(&message_, 0, sizeof(message_));
  memset(&dropped_, 0, sizeof(dropped_));
  resetStats();
}

void Json0Decoder::resetStats() { memset(&stats_, 0, sizeof(stats_)); }

DecodeEvent Json0Decoder::feed(uint8_t byte) {
  switch (framer_.push(byte)) {
    case LineFramer::Result::Line:
      return decodeLine(framer_.line(), framer_.length());
    case LineFramer::Result::Overflow:
      dropped_.has_s = false;
      dropped_.has_t = false;
      return drop(DropReason::TooLong);
    case LineFramer::Result::None:
      break;
  }
  return DecodeEvent::None;
}

DecodeEvent Json0Decoder::drop(DropReason reason) {
  dropped_.reason = reason;
  ++stats_.dropped[static_cast<size_t>(reason)];
  return DecodeEvent::Dropped;
}

DecodeEvent Json0Decoder::decodeLine(const char* line, size_t length) {
  dropped_.has_s = false;
  dropped_.has_t = false;
  dropped_.t[0] = '\0';

  // Over kMaxLine is too long whatever the line is, "#" debug lines too, as in
  // Python's decode_line(): a line is dropped the same whether the framer cut
  // it off (Overflow) or it is handed here whole.
  if (length > kMaxLine) return drop(DropReason::TooLong);
  if (length > 0 && line[length - 1] == '\r') --length;  // Arduino println
  if (length == 0) return DecodeEvent::None;
  if (line[0] == '#') {
    // A debug line. Trim like Python's str.strip() on ASCII.
    static const char kSpace[] = " \t\n\r\x0b\x0c\x1c\x1d\x1e\x1f";
    size_t begin = 1;
    size_t end = length;
    while (begin < end && strchr(kSpace, line[begin]) != nullptr && line[begin] != '\0') ++begin;
    while (end > begin && strchr(kSpace, line[end - 1]) != nullptr && line[end - 1] != '\0') --end;
    debug_ = line + begin;
    debug_length_ = end - begin;
    ++stats_.debug;
    return DecodeEvent::Debug;
  }
  if (length > kMaxLine - 1) return drop(DropReason::TooLong);  // longer than payload + "*XXXX"
  for (size_t i = 0; i < length; ++i) {
    if (static_cast<unsigned char>(line[i]) >= 0x80) return drop(DropReason::Encoding);
  }

  // <payload>*XXXX, with the last '*' and 4 uppercase hex digits.
  size_t star = length;
  while (star > 0 && line[star - 1] != '*') --star;
  if (star == 0 || length - star != 4) return drop(DropReason::Framing);
  uint16_t crc = 0;
  for (size_t i = star; i < length; ++i) {
    const char c = line[i];
    int digit = -1;
    if (c >= '0' && c <= '9') digit = c - '0';
    if (c >= 'A' && c <= 'F') digit = c - 'A' + 10;
    if (digit < 0) return drop(DropReason::Framing);
    crc = static_cast<uint16_t>((crc << 4) | digit);
  }
  const char* p = line;
  const size_t end = star - 1;  // the payload's length
  if (end > kMaxPayload) return drop(DropReason::TooLong);
  if (crc != crc16(p, end)) return drop(DropReason::Crc);

  if (!validator_.validate(p, end)) return drop(DropReason::Json);
  const size_t object = json::skipSpace(p, 0, end);
  if (kindAt(p, object) != Kind::Object) return drop(DropReason::Json);

  // The envelope: v, s, t.
  size_t v_at = 0, t_at = 0;
  bool has_v = false, has_t_string = false;
  forEachMember(p, object, end, [&](size_t k, size_t v) {
    if (stringIs(p, k, "v")) {
      has_v = true;
      v_at = v;
    } else if (stringIs(p, k, "s")) {
      int64_t s = 0;
      if (kindAt(p, v) == Kind::Int && json::toInt64(p, v, &s) && s >= 0 && s <= 0xFFFF) {
        dropped_.has_s = true;
        dropped_.s = static_cast<uint16_t>(s);
      }
    } else if (stringIs(p, k, "t") && kindAt(p, v) == Kind::String) {
      has_t_string = true;
      t_at = v;
      json::stringToUtf8(p, v, dropped_.t, sizeof(dropped_.t));
      dropped_.has_t = true;
    }
    return true;
  });

  int64_t version = -1;
  if (!has_v || kindAt(p, v_at) != Kind::Int || !json::toInt64(p, v_at, &version) ||
      version != kProtocolVersion) {
    return drop(DropReason::Version);
  }
  bool known = false;
  if (has_t_string) {
    for (size_t k = 0; k < kHostTypeCount && !known; ++k) {
      const HostType type = static_cast<HostType>(k);
      if (stringIs(p, t_at, hostTypeName(type))) {
        known = true;
        memset(&message_, 0, sizeof(message_));
        message_.type = type;
      }
    }
  }
  if (!known) return drop(DropReason::UnknownType);
  if (!dropped_.has_s || !readFields(p, object, end)) return drop(DropReason::Invalid);
  message_.s = dropped_.s;
  ++stats_.received;
  return DecodeEvent::Message;
}

bool Json0Decoder::readFields(const char* p, size_t object, size_t end) {
  HostMessage& m = message_;
  switch (m.type) {
    case HostType::GetCapabilities:
    case HostType::GetStatus:
    case HostType::Heartbeat:
      return forEachMember(p, object, end, [&](size_t k, size_t) { return isEnvelope(p, k); });

    case HostType::Hello: {
      HelloMessage& h = m.hello;
      bool has_host = false;
      bool has_protocols = false;
      return forEachMember(p, object, end,
                           [&](size_t k, size_t v) {
                             if (isEnvelope(p, k)) return true;
                             if (stringIs(p, k, "host")) {
                               if (kindAt(p, v) != Kind::String) return false;
                               h.host_len = static_cast<uint16_t>(
                                   json::stringToUtf8(p, v, h.host, sizeof(h.host)));
                               return has_host = true;
                             }
                             if (stringIs(p, k, "protocols")) {
                               if (kindAt(p, v) != Kind::Array) return false;
                               json::ElementReader items(p, v, end);
                               while (items.next()) {
                                 const size_t item = items.value();
                                 if (kindAt(p, item) != Kind::Int) return false;  // list[int]
                                 int64_t x = 0;
                                 if (json::toInt64(p, item, &x) && x == 0) h.lists_protocol_0 = true;
                                 ++h.protocol_count;
                               }
                               return has_protocols = h.protocol_count >= 1;
                             }
                             return false;
                           }) &&
             has_host && has_protocols;
    }

    case HostType::ConfigureJoint: {
      ConfigureJointMessage& c = m.configure_joint;
      bool has_ch = false, has_motor = false, has_encoder = false, has_limits = false;
      size_t used = 0;
      c.stop_mode = StopMode::Decel;
      return forEachMember(p, object, end,
                           [&](size_t k, size_t v) {
                             if (isEnvelope(p, k)) return true;
                             if (stringIs(p, k, "ch")) return has_ch = readChannel(p, v, &c.ch);
                             if (stringIs(p, k, "motor")) {
                               return has_motor = copySettings(p, v, end, &c, &used,
                                                               &c.motor_offset, &c.motor_len);
                             }
                             if (stringIs(p, k, "encoder")) {
                               return has_encoder = copySettings(p, v, end, &c, &used,
                                                                 &c.encoder_offset, &c.encoder_len);
                             }
                             if (stringIs(p, k, "limits")) {
                               return has_limits = readLimits(p, v, end, &c.limits);
                             }
                             if (stringIs(p, k, "pid")) {
                               if (kindAt(p, v) == Kind::Null) return true;
                               return c.has_pid = readPid(p, v, end, &c.pid);
                             }
                             if (stringIs(p, k, "stop_mode")) return readStopMode(p, v, &c.stop_mode);
                             return false;
                           }) &&
             has_ch && has_motor && has_encoder && has_limits;
    }

    case HostType::Enable:
    case HostType::Disable:
    case HostType::GetFeedback:
    case HostType::ClearFault: {
      OptionalChannel& ch = m.type == HostType::Enable    ? m.enable
                            : m.type == HostType::Disable ? m.disable
                            : m.type == HostType::GetFeedback ? m.get_feedback
                                                              : m.clear_fault;
      return forEachMember(p, object, end, [&](size_t k, size_t v) {
        if (isEnvelope(p, k)) return true;
        if (stringIs(p, k, "ch")) return readOptionalChannel(p, v, &ch);
        return false;
      });
    }

    case HostType::SetPosition: {
      SetPositionMessage& sp = m.set_position;
      bool has_ch = false, has_pos = false;
      return forEachMember(p, object, end,
                           [&](size_t k, size_t v) {
                             if (isEnvelope(p, k)) return true;
                             if (stringIs(p, k, "ch")) return has_ch = readChannel(p, v, &sp.ch);
                             if (stringIs(p, k, "pos")) return has_pos = readNumber(p, v, &sp.pos);
                             if (stringIs(p, k, "vel_max")) {
                               if (kindAt(p, v) == Kind::Null) return true;
                               return sp.has_vel_max =
                                          readNumber(p, v, &sp.vel_max) && sp.vel_max > 0;
                             }
                             if (stringIs(p, k, "ack")) {
                               if (kindAt(p, v) == Kind::Null) return true;
                               return sp.has_ack = readBool(p, v, &sp.ack);
                             }
                             return false;
                           }) &&
             has_ch && has_pos;
    }

    case HostType::SetVelocity: {
      SetVelocityMessage& sv = m.set_velocity;
      bool has_ch = false, has_vel = false;
      return forEachMember(p, object, end,
                           [&](size_t k, size_t v) {
                             if (isEnvelope(p, k)) return true;
                             if (stringIs(p, k, "ch")) return has_ch = readChannel(p, v, &sv.ch);
                             if (stringIs(p, k, "vel")) return has_vel = readNumber(p, v, &sv.vel);
                             if (stringIs(p, k, "ack")) {
                               if (kindAt(p, v) == Kind::Null) return true;
                               return sv.has_ack = readBool(p, v, &sv.ack);
                             }
                             return false;
                           }) &&
             has_ch && has_vel;
    }

    case HostType::SetTelemetry: {
      SetTelemetryMessage& st = m.set_telemetry;
      bool has_rate = false, has_fields = false;
      return forEachMember(
                 p, object, end,
                 [&](size_t k, size_t v) {
                   if (isEnvelope(p, k)) return true;
                   if (stringIs(p, k, "rate_hz")) {
                     if (kindAt(p, v) != Kind::Int) return false;
                     int64_t rate = 0;
                     if (!json::toInt64(p, v, &rate)) {
                       // Beyond int64: Python accepts any int >= 0. Saturate.
                       if (p[v] == '-') return false;
                       rate = INT64_MAX;
                     }
                     if (rate < 0) return false;
                     st.rate_hz = rate > 0xFFFFFFFF ? 0xFFFFFFFFu : static_cast<uint32_t>(rate);
                     return has_rate = true;
                   }
                   if (stringIs(p, k, "fields")) {
                     if (kindAt(p, v) != Kind::Array) return false;
                     json::ElementReader items(p, v, end);
                     while (items.next()) {
                       if (st.field_count == kMaxTelemetryFieldsInMessage) return false;
                       if (!readTelemetryField(p, items.value(), &st.fields[st.field_count])) {
                         return false;
                       }
                       ++st.field_count;
                     }
                     return has_fields = st.field_count >= 1;
                   }
                   return false;
                 }) &&
             has_rate && has_fields;
    }

    case HostType::Stop: {
      StopMessage& st = m.stop;
      st.mode = StopMode::Decel;
      return forEachMember(p, object, end, [&](size_t k, size_t v) {
        if (isEnvelope(p, k)) return true;
        if (stringIs(p, k, "ch")) return readOptionalChannel(p, v, &st.ch);
        if (stringIs(p, k, "mode")) return readStopMode(p, v, &st.mode);
        return false;
      });
    }

    case HostType::SetGains: {
      SetGainsMessage& sg = m.set_gains;
      bool has_ch = false, has_gains = false;
      return forEachMember(p, object, end,
                           [&](size_t k, size_t v) {
                             if (isEnvelope(p, k)) return true;
                             if (stringIs(p, k, "ch")) return has_ch = readChannel(p, v, &sg.ch);
                             if (stringIs(p, k, "gains")) {
                               return has_gains = readGains(p, v, end, &sg);
                             }
                             return false;
                           }) &&
             has_ch && has_gains;
    }

    case HostType::SetZero: {
      SetZeroMessage& sz = m.set_zero;
      bool has_ch = false, has_pos = false;
      return forEachMember(p, object, end,
                           [&](size_t k, size_t v) {
                             if (isEnvelope(p, k)) return true;
                             if (stringIs(p, k, "ch")) return has_ch = readChannel(p, v, &sz.ch);
                             if (stringIs(p, k, "pos")) return has_pos = readNumber(p, v, &sz.pos);
                             return false;
                           }) &&
             has_ch && has_pos;
    }
  }
  return false;
}

// ---- Driver settings -------------------------------------------------------------

namespace {

// The value of `key` in the checked object, or false.
bool findSetting(const char* object, const char* key, size_t* value, size_t* end) {
  *end = strlen(object);
  const size_t start = json::skipSpace(object, 0, *end);
  if (start >= *end || object[start] != '{') return false;
  json::MemberReader members(object, start, *end);
  while (members.next()) {
    if (stringIs(object, members.key(), key)) {
      *value = members.value();
      return true;
    }
  }
  return false;
}

}  // namespace

bool hasSetting(const char* object, const char* key) {
  size_t v = 0, end = 0;
  return findSetting(object, key, &v, &end);
}

bool settingNumber(const char* object, const char* key, double* out) {
  size_t v = 0, end = 0;
  return findSetting(object, key, &v, &end) && readNumber(object, v, out);
}

bool settingInt(const char* object, const char* key, int64_t* out) {
  size_t v = 0, end = 0;
  return findSetting(object, key, &v, &end) && kindAt(object, v) == Kind::Int &&
         json::toInt64(object, v, out);
}

bool settingBool(const char* object, const char* key, bool* out) {
  size_t v = 0, end = 0;
  return findSetting(object, key, &v, &end) && readBool(object, v, out);
}

bool settingString(const char* object, const char* key, char* out, size_t cap) {
  size_t v = 0, end = 0;
  if (!findSetting(object, key, &v, &end) || kindAt(object, v) != Kind::String) return false;
  json::stringToUtf8(object, v, out, cap);
  return true;
}

}  // namespace protocol
}  // namespace robosim
