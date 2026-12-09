#include "protocol/encoder.h"

#include <float.h>
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "protocol/cobs.h"
#include "protocol/crc16.h"

namespace robosim {
namespace protocol {

// ---- Numbers ---------------------------------------------------------------------

namespace {

// A decimal d.ddd x 10^exponent with `count` significant digits.
struct Decimal {
  bool negative;
  char digits[20];
  int count;
  int exponent;
};

// The nearest decimal to x with `count` significant digits (printf rounds correctly).
Decimal nearestDecimal(double x, int count) {
  char text[40];
#if defined(__AVR__)
  // avr-libc's printf has no floating point by default: dtostre() instead.
  dtostre(x, text, static_cast<unsigned char>(count - 1), 0);  // "[-]d.ddde[+-]XX"
#else
  snprintf(text, sizeof(text), "%.*e", count - 1, x);  // "[-]d.ddde[+-]XX"
#endif
  Decimal d{};
  const char* q = text;
  d.negative = *q == '-';
  if (d.negative) ++q;
  for (; *q != 'e'; ++q) {
    if (*q != '.') d.digits[d.count++] = *q;
  }
  d.exponent = atoi(q + 1);
  return d;
}

#if defined(__AVR__)

// On AVR a double is a 32-bit float, and avr-libc's strtod() isn't correctly
// rounded, so the read-back test below can't be trusted there (and each try
// costs ~100 µs at 16 MHz). Seven significant digits keep a float to within
// about one unit in its last place, in one dtostre() call (~120 µs); Python
// reads them as the nearest double. Not repr()'s shortest text, but the same
// layout. HARDWARE_ABSTRACTION.md §6.
constexpr int kAvrDigits = 7;

Decimal shortestDecimal(double x) { return nearestDecimal(x, kAvrDigits); }

#else

// The next decimal with as many digits, away from zero (up) or towards it.
Decimal step(Decimal d, bool up) {
  int k = d.count - 1;
  if (up) {
    while (k >= 0 && d.digits[k] == '9') d.digits[k--] = '0';
    if (k >= 0) {
      ++d.digits[k];
    } else {  // 9.99 -> 10.0
      d.digits[0] = '1';
      ++d.exponent;
    }
  } else {
    while (k > 0 && d.digits[k] == '0') d.digits[k--] = '9';
    --d.digits[k];
    if (d.digits[0] == '0') {  // 1.00 -> 0.999: 9.99, one power of ten lower
      for (int i = 0; i < d.count; ++i) d.digits[i] = '9';
      --d.exponent;
    }
  }
  return d;
}

bool readsBackAs(const Decimal& d, double x) {
  char text[48];
  size_t n = 0;
  if (d.negative) text[n++] = '-';
  for (int i = 0; i < d.count; ++i) text[n++] = d.digits[i];
  snprintf(text + n, sizeof(text) - n, "e%d", d.exponent - (d.count - 1));
  return strtod(text, nullptr) == x;
}

// The shortest decimal that reads back as x, and of those the nearest to x:
// what Python's repr() writes (David Gay's dtoa, mode 0).
Decimal shortestDecimal(double x) {
  int exponent2 = 0;
  const double fraction = frexp(fabs(x), &exponent2);
  if (fabs(x) >= DBL_MIN && fraction != 0.5) {
    // A normal double that isn't a power of two: its neighbours are evenly
    // spaced, so if any decimal of a length reads back, the nearest one
    // does. And at most one 15-digit decimal is that close, so when the
    // nearest 15-digit one reads back, dropping its trailing zeros gives the
    // shortest.
    for (int count = 15; count < 17; ++count) {
      const Decimal d = nearestDecimal(x, count);
      if (readsBackAs(d, x)) return d;
    }
    return nearestDecimal(x, 17);  // always enough for a double
  }
  // A subnormal has fewer significant bits; below a power of two the gap is
  // half as wide as above it, so the nearest decimal may miss where its
  // neighbour doesn't. Try every length, and the neighbours too.
  for (int count = 1; count < 17; ++count) {
    const Decimal d = nearestDecimal(x, count);
    if (readsBackAs(d, x)) return d;
    const Decimal up = step(d, true);
    if (readsBackAs(up, x)) return up;
    const Decimal down = step(d, false);
    if (readsBackAs(down, x)) return down;
  }
  return nearestDecimal(x, 17);
}

#endif  // __AVR__

}  // namespace

size_t formatDouble(double x, char* out) {
  if (!isfinite(x)) return 0;
  if (x == 0) {
    const char* zero = signbit(x) ? "-0.0" : "0.0";
    strcpy(out, zero);
    return strlen(zero);
  }
  const Decimal d = shortestDecimal(x);
  int count = d.count;
  while (count > 1 && d.digits[count - 1] == '0') --count;
  const char* digits = d.digits;
  const int exponent = d.exponent;

  // Laid out like repr(): plain from 1e-4 up to 1e16, else with an exponent.
  size_t n = 0;
  if (d.negative) out[n++] = '-';
  const int point = exponent + 1;  // digits before the decimal point
  if (point > -4 && point <= 16) {
    if (point <= 0) {
      out[n++] = '0';
      out[n++] = '.';
      for (int k = 0; k < -point; ++k) out[n++] = '0';
      for (int k = 0; k < count; ++k) out[n++] = digits[k];
    } else if (point >= count) {
      for (int k = 0; k < count; ++k) out[n++] = digits[k];
      for (int k = count; k < point; ++k) out[n++] = '0';
      out[n++] = '.';
      out[n++] = '0';
    } else {
      for (int k = 0; k < count; ++k) {
        if (k == point) out[n++] = '.';
        out[n++] = digits[k];
      }
    }
  } else {
    out[n++] = digits[0];
    if (count > 1) {
      out[n++] = '.';
      for (int k = 1; k < count; ++k) out[n++] = digits[k];
    }
    n += static_cast<size_t>(snprintf(out + n, kMaxNumberText - n, "e%c%02d",
                                      exponent < 0 ? '-' : '+', abs(exponent)));
  }
  out[n] = '\0';
  return n;
}

// ---- JsonWriter ------------------------------------------------------------------

void JsonWriter::put(char c) {
  if (!ok_) return;
  if (length_ >= capacity_) {
    ok_ = false;
    return;
  }
  buffer_[length_++] = c;
}

void JsonWriter::put(const char* text, size_t n) {
  for (size_t i = 0; i < n; ++i) put(text[i]);
}

void JsonWriter::beforeValue() {
  if (after_key_) {
    after_key_ = false;
    return;
  }
  if (depth_ > 0) {
    if (!first_[depth_ - 1]) put(',');
    first_[depth_ - 1] = false;
  }
}

void JsonWriter::beginObject() {
  beforeValue();
  put('{');
  if (depth_ == kMaxDepth) {
    ok_ = false;
    return;
  }
  first_[depth_++] = true;
}

void JsonWriter::endObject() {
  if (depth_ > 0) --depth_;
  put('}');
}

void JsonWriter::beginArray() {
  beforeValue();
  put('[');
  if (depth_ == kMaxDepth) {
    ok_ = false;
    return;
  }
  first_[depth_++] = true;
}

void JsonWriter::endArray() {
  if (depth_ > 0) --depth_;
  put(']');
}

void JsonWriter::key(const char* name) {
  beforeValue();
  put('"');
  put(name, strlen(name));
  put('"');
  put(':');
  after_key_ = true;
}

void JsonWriter::stringKey(const char* utf8) {
  string(utf8);  // beforeValue(), then escaped as Python's json.dumps escapes a key
  put(':');
  after_key_ = true;
}

namespace {

// The low `bits` of a byte, as a uint32_t: shifted in 32 bits even where int
// has 16 (AVR), so `<< 12` and `<< 18` don't lose the high bits.
uint32_t low(unsigned char byte, unsigned bits) {
  return static_cast<uint32_t>(byte) & ((uint32_t{1} << bits) - 1u);
}

// Next code point of a UTF-8 string (lenient: surrogates pass, bad bytes
// become U+FFFD).
uint32_t nextCodePoint(const unsigned char** s) {
  const unsigned char* p = *s;
  const unsigned char c = p[0];
  uint32_t cp = 0xFFFD;
  size_t n = 1;
  if (c < 0x80) {
    cp = c;
  } else if ((c & 0xE0) == 0xC0 && (p[1] & 0xC0) == 0x80) {
    cp = (low(c, 5) << 6) | low(p[1], 6);
    n = 2;
  } else if ((c & 0xF0) == 0xE0 && (p[1] & 0xC0) == 0x80 && (p[2] & 0xC0) == 0x80) {
    cp = (low(c, 4) << 12) | (low(p[1], 6) << 6) | low(p[2], 6);
    n = 3;
  } else if ((c & 0xF8) == 0xF0 && (p[1] & 0xC0) == 0x80 && (p[2] & 0xC0) == 0x80 &&
             (p[3] & 0xC0) == 0x80) {
    cp = (low(c, 3) << 18) | (low(p[1], 6) << 12) | (low(p[2], 6) << 6) | low(p[3], 6);
    n = 4;
  }
  *s = p + n;
  return cp;
}

}  // namespace

void JsonWriter::string(const char* utf8) {
  beforeValue();
  put('"');
  const unsigned char* s = reinterpret_cast<const unsigned char*>(utf8 != nullptr ? utf8 : "");
  char escape[16];
  while (*s != 0) {
    const uint32_t cp = nextCodePoint(&s);
    switch (cp) {
      case '"':
        put("\\\"", 2);
        continue;
      case '\\':
        put("\\\\", 2);
        continue;
      case '\n':
        put("\\n", 2);
        continue;
      case '\r':
        put("\\r", 2);
        continue;
      case '\t':
        put("\\t", 2);
        continue;
      case '\b':
        put("\\b", 2);
        continue;
      case '\f':
        put("\\f", 2);
        continue;
      default:
        break;
    }
    if (cp >= 0x20 && cp < 0x7F) {  // Python escapes DEL too
      put(static_cast<char>(cp));
    } else if (cp < 0x10000) {
      put(escape, static_cast<size_t>(snprintf(escape, sizeof(escape), "\\u%04" PRIx32, cp)));
    } else {  // a surrogate pair, as Python's ensure_ascii writes it
      const uint32_t v = cp - 0x10000;
      put(escape, static_cast<size_t>(snprintf(escape, sizeof(escape),
                                               "\\u%04" PRIx32 "\\u%04" PRIx32,
                                               static_cast<uint32_t>(0xD800 + (v >> 10)),
                                               static_cast<uint32_t>(0xDC00 + (v & 0x3FF)))));
    }
  }
  put('"');
}

void JsonWriter::integer(uint64_t value) {
  beforeValue();
  char digits[24];
  size_t n = 0;
  do {
    digits[n++] = static_cast<char>('0' + value % 10);
    value /= 10;
  } while (value != 0);
  while (n > 0) put(digits[--n]);
}

void JsonWriter::number(double value) {
  beforeValue();
  char text[kMaxNumberText];
  const size_t n = formatDouble(value, text);
  if (n == 0) ok_ = false;  // NaN or infinity: Python refuses them too
  put(text, n);
}

void JsonWriter::boolean(bool value) {
  beforeValue();
  if (value) {
    put("true", 4);
  } else {
    put("false", 5);
  }
}

// ---- Json0Encoder ----------------------------------------------------------------

namespace {

void writeStrings(JsonWriter& w, const StringList& list) {
  w.beginArray();
  for (uint8_t i = 0; i < list.count; ++i) w.string(list.items[i]);
  w.endArray();
}

// `envelope`: v0's "v", "s" and "t" too (bin1 has them in the frame header).
void writeCapabilities(JsonWriter& w, const Capabilities& m, uint16_t s, size_t first,
                       size_t count, bool more, bool envelope = true) {
  w.beginObject();
  if (envelope) {
    w.key("v");
    w.integer(0);
    w.key("s");
    w.integer(s);
  }
  w.key("re");
  w.integer(m.re);
  if (envelope) {
    w.key("t");
    w.string("CAPABILITIES");
  }
  w.key("channels");
  w.beginArray();
  for (size_t i = first; i < first + count; ++i) {
    const ChannelCapabilities& c = m.channels[i];
    w.beginObject();
    w.key("ch");
    w.integer(c.ch);
    w.key("motor");
    writeStrings(w, c.motor);
    w.key("encoder");
    writeStrings(w, c.encoder);
    w.key("control");
    writeStrings(w, c.control);
    w.key("telemetry");
    w.beginArray();
    for (uint8_t k = 0; k < c.telemetry_count; ++k) w.string(telemetryFieldName(c.telemetry[k]));
    w.endArray();
    w.key("max_rate_hz");
    w.integer(c.max_rate_hz);
    if (c.gains.items != nullptr) {  // after max_rate_hz, as in the Python model (§4)
      w.key("gains");
      writeStrings(w, c.gains);
    }
#if ROBOSIM_DUAL_ENCODER
    if (c.encoder2.items != nullptr) {  // after gains (Phase 7, ADR-0025)
      w.key("encoder2");
      writeStrings(w, c.encoder2);
    }
#endif
    w.endObject();
  }
  w.endArray();
  w.key("watchdog_ms");
  w.integer(m.watchdog_ms);
  w.key("max_telemetry_hz");
  w.integer(m.max_telemetry_hz);
  w.key("features");
  writeStrings(w, m.features);
  if (more) {
    w.key("more");
    w.boolean(true);
  }
  w.endObject();
}

bool validCapabilities(const Capabilities& m) {
  if (m.watchdog_ms == 0 || m.max_telemetry_hz == 0) return false;
  for (uint8_t i = 0; i < m.channel_count; ++i) {
    if (m.channels[i].max_rate_hz == 0) return false;
  }
  return true;
}

}  // namespace

JsonWriter Json0Encoder::writer() {
  if (bin1()) {
    return JsonWriter(line_ + kFrameAt + kBin1Header, kMaxBin1Payload);
  }
  return JsonWriter(line_, kMaxPayload);
}

void Json0Encoder::writeEnvelope(JsonWriter& w, uint16_t s, const uint16_t* re, const char* type,
                                 uint8_t type_id) {
  w.beginObject();
  if (bin1()) {
    type_id_ = type_id;
    if (re != nullptr) {
      w.key("re");
      w.integer(*re);
    }
    return;
  }
  w.key("v");
  w.integer(0);
  w.key("s");
  w.integer(s);
  if (re != nullptr) {
    w.key("re");
    w.integer(*re);
  }
  w.key("t");
  w.string(type);
}

size_t Json0Encoder::finish(JsonWriter& w) {
  if (!w.ok()) {
    length_ = 0;
    line_[0] = '\0';
    return 0;
  }
  if (bin1()) return finishFrame(w.length());
  const size_t n = w.length();
  snprintf(line_ + n, sizeof(line_) - n, "*%04X\n", crc16(line_, n));
  length_ = n + 6;
  last_seq_ = seq_.next();
  return length_;
}

size_t Json0Encoder::fail() {
  length_ = 0;
  line_[0] = '\0';
  return 0;
}

size_t Json0Encoder::finishFrame(size_t payload) {
#if ROBOSIM_BIN1
  uint8_t* frame = reinterpret_cast<uint8_t*>(line_) + kFrameAt;
  frame[0] = kBin1Version;
  frame[1] = type_id_;
  writeU16(frame + 2, seq_.peek());
  const size_t body = kBin1Header + payload;
  writeU16(frame + body, crc16(frame, body));
  // In place: the frame starts kFrameAt bytes in, the most COBS adds to 512 bytes.
  static_assert(cobsMaxEncodedSize(kMaxFrame) - kMaxFrame <= kFrameAt, "COBS in place");
  uint8_t* out = reinterpret_cast<uint8_t*>(line_);
  const size_t n = cobsEncode(frame, body + kBin1Crc, out);
  out[n] = 0;
  length_ = n + 1;
  last_seq_ = seq_.next();
  return length_;
#else
  (void)payload;
  return 0;
#endif
}

size_t Json0Encoder::helloAck(const HelloAck& m) {
  if (m.encodings.count == 0) return 0;  // Python requires at least one
  JsonWriter w = writer();
  writeEnvelope(w, seq_.peek(), &m.re, "HELLO_ACK", kTypeHelloAck);
  w.key("device");
  w.string(m.device);
  w.key("board");
  w.string(m.board);
  w.key("fw");
  w.string(m.fw);
  w.key("protocol");
  w.integer(m.protocol);
  w.key("uid");
  w.string(m.uid);
  w.key("channels");
  w.integer(m.channels);
  w.key("encodings");
  writeStrings(w, m.encodings);
  w.endObject();
  return finish(w);
}

size_t Json0Encoder::capabilities(const Capabilities& m, size_t* next_channel) {
  const size_t first = *next_channel;
  const size_t total = m.channel_count;
  if (first > total || !validCapabilities(m)) return 0;
  // Measured with the longest "s", so the real line is never longer.
  auto fits = [&](size_t count, bool more) {
    JsonWriter probe(line_, kMaxPayload);
    writeCapabilities(probe, m, 0xFFFF, first, count, more);
    return probe.ok();
  };
  size_t count = 0;
  bool more = false;
  if (first == 0 && fits(total, false)) {
    count = total;  // the usual case: one line, no "more"
  } else {
    while (first + count < total && fits(count + 1, true)) ++count;
    if (count == 0) return 0;  // one channel alone is too long
    more = first + count < total;
  }
  JsonWriter w = writer();
  type_id_ = kTypeCapabilities;
  writeCapabilities(w, m, seq_.peek(), first, count, more, !bin1());
  const size_t n = finish(w);
  if (n != 0) *next_channel = first + count;
  return n;
}

size_t Json0Encoder::status(const Status& m) {
  JsonWriter w = writer();
  writeEnvelope(w, seq_.peek(), &m.re, "STATUS", kTypeStatus);
  w.key("state");
  w.string(deviceStateName(m.state));
  w.key("channels");
  w.beginArray();
  for (uint8_t i = 0; i < m.channel_count; ++i) {
    const ChannelStatus& c = m.channels[i];
    w.beginObject();
    w.key("enabled");
    w.boolean(c.enabled);
    if (c.fault != nullptr) {
      w.key("fault");
      w.string(c.fault);
    }
    w.key("homed");
    w.boolean(c.homed);
    w.endObject();
  }
  w.endArray();
  w.key("uptime_ms");
  w.integer(m.uptime_ms);
  if (m.has_vbus) {
    w.key("vbus");
    w.number(m.vbus);
  }
  w.endObject();
  return finish(w);
}

size_t Json0Encoder::ack(uint16_t re) {
  if (bin1()) {  // fast: re u16
    type_id_ = kTypeAck;
    writeU16(reinterpret_cast<uint8_t*>(line_) + kFrameAt + kBin1Header, re);
    return finishFrame(2);
  }
  JsonWriter w = writer();
  writeEnvelope(w, seq_.peek(), &re, "ACK", kTypeAck);
  w.endObject();
  return finish(w);
}

size_t Json0Encoder::nack(uint16_t re, const char* code, const char* msg) {
  JsonWriter w = writer();
  writeEnvelope(w, seq_.peek(), &re, "NACK", kTypeNack);
  w.key("code");
  w.string(code);
  w.key("msg");
  w.string(msg);
  w.endObject();
  return finish(w);
}

size_t Json0Encoder::feedback(const Feedback& m) {
  JsonWriter w = writer();
  writeEnvelope(w, seq_.peek(), nullptr, "FEEDBACK", kTypeFeedback);
  if (m.has_re) {  // after "t": the Python model declares it there
    w.key("re");
    w.integer(m.re);
  }
  w.key("ch");
  w.integer(m.ch);
  w.key("pos");
  w.number(m.pos);
  w.key("vel");
  w.number(m.vel);
  if (m.has_cur) {
    w.key("cur");
    w.number(m.cur);
  }
  w.key("t_us");
  w.integer(m.t_us);
  w.endObject();
  return finish(w);
}

size_t Json0Encoder::telemetry(const Telemetry& m) {
  if (bin1()) {  // fast: t_us u64, n u8, then f32 x rows x n
    const size_t values = static_cast<size_t>(m.rows) * m.cols;
    const size_t payload = 9 + 4 * values;
    if ((m.rows > 0 && m.cols == 0) || payload > kMaxBin1Payload) return fail();
    uint8_t* p = reinterpret_cast<uint8_t*>(line_) + kFrameAt + kBin1Header;
    writeU64(p, m.t_us);
    p[8] = m.rows > 0 ? m.cols : 0;
    for (size_t i = 0; i < values; ++i) {
      if (!writeF32(p + 9 + 4 * i, m.values[i])) return fail();  // not finite, or beyond float32
    }
    type_id_ = kTypeTelemetry;
    return finishFrame(payload);
  }
  JsonWriter w = writer();
  writeEnvelope(w, seq_.peek(), nullptr, "TELEMETRY", kTypeTelemetry);
  w.key("t_us");
  w.integer(m.t_us);
  w.key("d");
  w.beginArray();
  for (uint8_t r = 0; r < m.rows; ++r) {
    w.beginArray();
    for (uint8_t c = 0; c < m.cols; ++c) w.number(m.values[r * m.cols + c]);
    w.endArray();
  }
  w.endArray();
  w.endObject();
  return finish(w);
}

size_t Json0Encoder::fault(const Fault& m) {
  JsonWriter w = writer();
  writeEnvelope(w, seq_.peek(), nullptr, "FAULT", kTypeFault);
  if (m.has_ch) {
    w.key("ch");
    w.integer(m.ch);
  }
  w.key("code");
  w.string(m.code);
  w.key("msg");
  w.string(m.msg);
  w.endObject();
  return finish(w);
}

#if ROBOSIM_GET_GAINS
size_t Json0Encoder::gains(const Gains& m) {
  JsonWriter w = writer();
  writeEnvelope(w, seq_.peek(), &m.re, "GAINS", kTypeGains);
  w.key("ch");
  w.integer(m.ch);
  w.key("gains");
  w.beginObject();
  for (uint8_t i = 0; i < m.count; ++i) {
    if (!(m.values[i] >= 0)) return fail();  // GainValue: >= 0 (NaN too: not sent)
    w.stringKey(m.names[i]);
    w.number(m.values[i]);
  }
  w.endObject();
  w.endObject();
  return finish(w);
}
#endif

#if ROBOSIM_TEST_MOVE
size_t Json0Encoder::testMoveDone(const TestMoveDone& m) {
  JsonWriter w = writer();
  writeEnvelope(w, seq_.peek(), nullptr, "TEST_MOVE_DONE", kTypeTestMoveDone);
  w.key("ch");
  w.integer(m.ch);
  w.key("end");
  w.string(testMoveEndName(m.end));
  w.key("moved");
  w.number(m.moved);
  if (m.has_moved2) {
    w.key("moved2");
    w.number(m.moved2);
  }
  w.key("ms");
  w.integer(m.ms);
  w.endObject();
  return finish(w);
}
#endif

}  // namespace protocol
}  // namespace robosim
