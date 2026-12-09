#include "summary.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

namespace testing {

using namespace robosim::protocol;
using json::Kind;

namespace {

std::string num(double x) {
  char text[40];
  snprintf(text, sizeof(text), "%.17g", x);
  return text;
}

std::string channel(const OptionalChannel& ch) {
  return ch.present ? std::to_string(ch.ch) : std::string("-");
}

std::string ack(bool has, bool value) {
  if (!has) return "-";
  return value ? "true" : "false";
}

// Python's ensure_ascii string escaping, from UTF-8 (surrogates allowed).
void pyString(const char* utf8, size_t n, std::string& out) {
  const unsigned char* s = reinterpret_cast<const unsigned char*>(utf8);
  out += '"';
  size_t i = 0;
  while (i < n) {
    uint32_t cp = s[i];
    size_t len = 1;
    if (cp >= 0xF0) {
      cp = ((cp & 0x07u) << 18) | ((s[i + 1] & 0x3Fu) << 12) | ((s[i + 2] & 0x3Fu) << 6) |
           (s[i + 3] & 0x3Fu);
      len = 4;
    } else if (cp >= 0xE0) {
      cp = ((cp & 0x0Fu) << 12) | ((s[i + 1] & 0x3Fu) << 6) | (s[i + 2] & 0x3Fu);
      len = 3;
    } else if (cp >= 0xC0) {
      cp = ((cp & 0x1Fu) << 6) | (s[i + 1] & 0x3Fu);
      len = 2;
    }
    i += len;
    char escape[16];
    switch (cp) {
      case '"':
        out += "\\\"";
        continue;
      case '\\':
        out += "\\\\";
        continue;
      case '\n':
        out += "\\n";
        continue;
      case '\r':
        out += "\\r";
        continue;
      case '\t':
        out += "\\t";
        continue;
      case '\b':
        out += "\\b";
        continue;
      case '\f':
        out += "\\f";
        continue;
      default:
        break;
    }
    if (cp >= 0x20 && cp < 0x7F) {
      out += static_cast<char>(cp);
    } else if (cp < 0x10000) {
      snprintf(escape, sizeof(escape), "\\u%04x", cp);
      out += escape;
    } else {
      const uint32_t v = cp - 0x10000;
      snprintf(escape, sizeof(escape), "\\u%04x\\u%04x", 0xD800 + (v >> 10),
               0xDC00 + (v & 0x3FF));
      out += escape;
    }
  }
  out += '"';
}

void canonical(const char* p, size_t v, size_t end, std::string& out) {
  switch (json::kindAt(p, v)) {
    case Kind::Object: {
      out += '{';
      json::MemberReader members(p, v, end);
      bool first = true;
      while (members.next()) {
        if (!first) out += ',';
        first = false;
        canonical(p, members.key(), end, out);
        out += ':';
        canonical(p, members.value(), end, out);
      }
      out += '}';
      return;
    }
    case Kind::Array: {
      out += '[';
      json::ElementReader items(p, v, end);
      bool first = true;
      while (items.next()) {
        if (!first) out += ',';
        first = false;
        canonical(p, items.value(), end, out);
      }
      out += ']';
      return;
    }
    case Kind::String: {
      static char text[4 * kMaxPayload + 1];
      const size_t n = json::stringToUtf8(p, v, text, sizeof(text));
      pyString(text, n, out);
      return;
    }
    case Kind::Int: {
      std::string digits(p + v, json::valueEnd(p, v, end) - v);
      out += digits == "-0" ? "0" : digits;  // Python's int("-0") is 0
      return;
    }
    case Kind::Float: {
      const double x = json::toDouble(p, v);
      char text[kMaxNumberText];
      if (isinf(x)) {
        out += x > 0 ? "Infinity" : "-Infinity";
      } else {
        formatDouble(x, text);
        out += text;
      }
      return;
    }
    case Kind::True:
      out += "true";
      return;
    case Kind::False:
      out += "false";
      return;
    case Kind::Null:
      out += "null";
      return;
    case Kind::NaN:
      out += "NaN";
      return;
    case Kind::Infinity:
      out += "Infinity";
      return;
    case Kind::NegInfinity:
      out += "-Infinity";
      return;
  }
}

}  // namespace

std::string escapeBytes(const char* data, size_t length) {
  std::string out;
  for (size_t i = 0; i < length; ++i) {
    const unsigned char b = static_cast<unsigned char>(data[i]);
    if (b >= 0x20 && b < 0x7F && b != '"' && b != '\\') {
      out += static_cast<char>(b);
    } else {
      char hex[8];
      snprintf(hex, sizeof(hex), "\\x%02x", b);
      out += hex;
    }
  }
  return out;
}

std::string canonicalJson(const char* text) {
  std::string out;
  const size_t end = strlen(text);
  canonical(text, json::skipSpace(text, 0, end), end, out);
  return out;
}

std::string summarize(const Json0Decoder& decoder, DecodeEvent event) {
  switch (event) {
    case DecodeEvent::None:
      return "";
    case DecodeEvent::Debug: {
      // Python decodes the text as ASCII with errors="replace": U+FFFD per byte.
      std::string text;
      for (size_t i = 0; i < decoder.debugLength(); ++i) {
        const char c = decoder.debugText()[i];
        if (static_cast<unsigned char>(c) >= 0x80) {
          text += "\xEF\xBF\xBD";
        } else {
          text += c;
        }
      }
      return "debug \"" + escapeBytes(text.data(), text.size()) + "\"";
    }
    case DecodeEvent::Dropped: {
      const DroppedLine& d = decoder.dropped();
      std::string text = std::string("drop ") + dropReasonName(d.reason);
      if (d.has_s) text += " s=" + std::to_string(d.s);
      if (d.has_t) text += " t=\"" + escapeBytes(d.t, strlen(d.t)) + "\"";
      return text;
    }
    case DecodeEvent::Message:
      break;
  }
  const HostMessage& m = decoder.message();
  std::string text = std::string("msg ") + hostTypeName(m.type) + " s=" + std::to_string(m.s);
  switch (m.type) {
    case HostType::Hello:
      text += " host=\"" + escapeBytes(m.hello.host, m.hello.host_len) + "\"";
      text += " protocols=" + std::to_string(m.hello.protocol_count);
      text += " has0=" + std::to_string(m.hello.lists_protocol_0 ? 1 : 0);
      break;
    case HostType::ConfigureJoint: {
      const ConfigureJointMessage& c = m.configure_joint;
      text += " ch=" + std::to_string(c.ch);
      text += " motor=" + canonicalJson(c.motor());
      text += " encoder=" + canonicalJson(c.encoder());
      text += " limits=" + num(c.limits.min) + "," + num(c.limits.max) + "," +
              num(c.limits.vel) + "," + num(c.limits.acc);
      if (c.has_pid) {
        text += " pid=" + num(c.pid.kp) + "," + num(c.pid.ki) + "," + num(c.pid.kd) + "," +
                (c.pid.has_i_max ? num(c.pid.i_max) : std::string("-"));
      } else {
        text += " pid=-";
      }
      text += std::string(" stop=") + stopModeName(c.stop_mode);
      // Phase 7's fields, only when one is given (as the Python summary).
      if (c.has_encoder2 || c.pid_source != PidSourceField::Absent || c.has_test_move_max) {
        text += " encoder2=" + (c.has_encoder2 ? canonicalJson(c.encoder2()) : std::string("-"));
        text += std::string(" pid_source=") +
                (c.pid_source == PidSourceField::Motor   ? "motor"
                 : c.pid_source == PidSourceField::Joint ? "joint"
                                                         : "-");
        text += " test_move_max=" + (c.has_test_move_max ? num(c.test_move_max) : std::string("-"));
      }
      break;
    }
    case HostType::Enable:
      text += " ch=" + channel(m.enable);
      break;
    case HostType::Disable:
      text += " ch=" + channel(m.disable);
      break;
    case HostType::GetFeedback:
      text += " ch=" + channel(m.get_feedback);
      break;
    case HostType::ClearFault:
      text += " ch=" + channel(m.clear_fault);
      break;
    case HostType::SetPosition: {
      const SetPositionMessage& p = m.set_position;
      text += " ch=" + std::to_string(p.ch) + " pos=" + num(p.pos);
      text += " vel_max=" + (p.has_vel_max ? num(p.vel_max) : std::string("-"));
      text += " ack=" + ack(p.has_ack, p.ack);
      break;
    }
    case HostType::SetVelocity: {
      const SetVelocityMessage& v = m.set_velocity;
      text += " ch=" + std::to_string(v.ch) + " vel=" + num(v.vel);
      text += " ack=" + ack(v.has_ack, v.ack);
      break;
    }
    case HostType::SetTelemetry: {
      const SetTelemetryMessage& t = m.set_telemetry;
      text += " rate=" + std::to_string(t.rate_hz) + " fields=";
      for (size_t i = 0; i < t.field_count; ++i) {
        if (i > 0) text += ",";
        text += telemetryFieldName(t.fields[i]);
      }
      break;
    }
    case HostType::Stop:
      text += " ch=" + channel(m.stop.ch) + " mode=" + stopModeName(m.stop.mode);
      break;
    case HostType::SetZero:
      text += " ch=" + std::to_string(m.set_zero.ch) + " pos=" + num(m.set_zero.pos);
      break;
    case HostType::SetGains: {
      // The entries kept: "name"=value, ".." after a cut name; "+N" for the rest.
      const SetGainsMessage& g = m.set_gains;
      text += " ch=" + std::to_string(g.ch) + " n=" + std::to_string(g.total) + " gains=";
      for (size_t i = 0; i < g.count; ++i) {
        if (i > 0) text += ",";
        text += "\"" + escapeBytes(g.gains[i].name, g.gains[i].name_len) + "\"";
        if (g.gains[i].cut) text += "..";
        text += "=" + num(g.gains[i].value);
      }
      if (g.total > g.count) text += " +" + std::to_string(g.total - g.count);
      break;
    }
    case HostType::SetEncoding:
      text += " encoding=\"" +
              escapeBytes(m.set_encoding.encoding, m.set_encoding.encoding_len) + "\"";
      break;
    case HostType::GetGains:
      text += " ch=" + std::to_string(m.get_gains.ch);
      break;
    case HostType::TestMove: {
      const TestMoveMessage& t = m.test_move;
      text += " ch=" + std::to_string(t.ch) + " travel=" + num(t.travel) + " duty=" + num(t.duty) +
              " timeout_ms=" + std::to_string(t.timeout_ms);
      break;
    }
    case HostType::GetCapabilities:
    case HostType::GetStatus:
    case HostType::Heartbeat:
      break;
  }
  return text;
}

std::string decodeBytewise(Json0Decoder& decoder, const char* data, size_t length) {
  std::string out;
  for (size_t i = 0; i < length; ++i) {
    const DecodeEvent event = decoder.feed(static_cast<uint8_t>(data[i]));
    if (event == DecodeEvent::None) continue;
    if (!out.empty()) out += '\n';
    out += summarize(decoder, event);
  }
  return out;
}

}  // namespace testing
