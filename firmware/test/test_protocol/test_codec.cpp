// The codec on its own: CRC, framing, decoded fields, the encoder.
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <unity.h>

#include <string>

#include "summary.h"
#include "tests.h"

using namespace robosim::protocol;

namespace {

// Frames a payload: "<payload>*XXXX\n".
std::string frame(const std::string& payload) {
  char crc[8];
  snprintf(crc, sizeof(crc), "*%04X\n", crc16(payload.data(), payload.size()));
  return payload + crc;
}

std::string feedAll(Json0Decoder& decoder, const std::string& data) {
  return testing::decodeBytewise(decoder, data.data(), data.size());
}

DecodeEvent feedLine(Json0Decoder& decoder, const std::string& line) {
  DecodeEvent last = DecodeEvent::None;
  for (char c : line) {
    const DecodeEvent event = decoder.feed(static_cast<uint8_t>(c));
    if (event != DecodeEvent::None) last = event;
  }
  return last;
}

// A HELLO whose payload is exactly n bytes.
std::string helloOfSize(size_t n) {
  const std::string head = R"({"v":0,"s":1,"t":"HELLO","protocols":[0],"host":")";
  const std::string tail = R"("})";
  return head + std::string(n - head.size() - tail.size(), 'x') + tail;
}

// Checks one encoded line: framing, CRC, strict JSON, and the envelope.
void checkLine(const char* line, size_t n, uint16_t s) {
  TEST_ASSERT_TRUE(n >= 8);
  TEST_ASSERT_EQUAL_CHAR('\n', line[n - 1]);
  TEST_ASSERT_EQUAL_CHAR('*', line[n - 6]);
  const size_t payload = n - 6;
  TEST_ASSERT_TRUE(payload <= kMaxPayload);
  char crc[8];
  snprintf(crc, sizeof(crc), "%04X", crc16(line, payload));
  TEST_ASSERT_EQUAL_MEMORY(crc, line + payload + 1, 4);
  static json::Validator validator;
  TEST_ASSERT_TRUE_MESSAGE(validator.validate(line, payload), line);
  char head[24];
  snprintf(head, sizeof(head), "{\"v\":0,\"s\":%u,", s);
  TEST_ASSERT_EQUAL_MEMORY(head, line, strlen(head));
  for (size_t i = 0; i < n; ++i) TEST_ASSERT_TRUE(static_cast<unsigned char>(line[i]) < 0x80);
}

struct Rng {
  uint64_t state;
  uint64_t next() {
    state ^= state << 13;
    state ^= state >> 7;
    state ^= state << 17;
    return state;
  }
  uint32_t below(uint32_t n) { return static_cast<uint32_t>(next() % n); }
  double anyDouble() {
    for (;;) {
      uint64_t bits = next();
      double x = 0;
      memcpy(&x, &bits, sizeof(x));
      if (isfinite(x)) return x;
    }
  }
  double number() {
    switch (below(5)) {
      case 0:
        return anyDouble();
      case 1:
        return static_cast<double>(static_cast<int64_t>(next() % 2000001) - 1000000) / 1000.0;
      case 2:
        return ldexp(1.0, static_cast<int>(below(2098)) - 1074);
      case 3:
        return (static_cast<double>(next() % 1000000) / 1e6 - 0.5) * pow(10.0, below(40) - 20.0);
      default:
        return below(2) ? 0.0 : -0.0;
    }
  }
};

}  // namespace

void test_crc_check_value() {
  TEST_ASSERT_EQUAL_HEX16(0x29B1, crc16("123456789", 9));
  TEST_ASSERT_EQUAL_HEX16(0xFFFF, crc16("", 0));
  TEST_ASSERT_EQUAL_HEX16(0x29B1, crc16("6789", 4, crc16("12345", 5)));  // a running CRC
}

void test_512_byte_payload_passes_and_513_is_too_long() {
  const std::string ok = helloOfSize(kMaxPayload);
  TEST_ASSERT_EQUAL_size_t(512, ok.size());
  Json0Decoder decoder;
  TEST_ASSERT_EQUAL(static_cast<int>(DecodeEvent::Message),
                    static_cast<int>(feedLine(decoder, frame(ok))));
  TEST_ASSERT_EQUAL_STRING("HELLO", hostTypeName(decoder.message().type));
  TEST_ASSERT_EQUAL_size_t(kMaxHostName, decoder.message().hello.host_len);  // cut, still valid

  for (size_t n : {kMaxPayload + 1, kMaxPayload + 2, kMaxPayload + 100}) {
    TEST_ASSERT_EQUAL(static_cast<int>(DecodeEvent::Dropped),
                      static_cast<int>(feedLine(decoder, frame(helloOfSize(n)))));
    TEST_ASSERT_EQUAL_STRING("too_long", dropReasonName(decoder.dropped().reason));
  }
  TEST_ASSERT_EQUAL_UINT32(3, decoder.stats().droppedFor(DropReason::TooLong));
  TEST_ASSERT_EQUAL_UINT32(1, decoder.stats().received);
}

void test_one_byte_at_a_time_equals_a_whole_line() {
  const std::string lines[] = {
      R"({"v":0,"s":3,"t":"CONFIGURE_JOINT","ch":0,"motor":{"type":"stepper_closed_loop","steps_per_rev":200,"microsteps":16},"encoder":{"type":"as5047_spi","cpr":16384},"limits":{"min":-6.28,"max":6.28,"vel":12.0,"acc":60.0},"stop_mode":"decel"}*103C)",
      R"({"v":0,"s":17,"t":"SET_POSITION","ch":0,"pos":1.5708}*73F9)",
      R"({"v":0,"s":17,"t":"SET_POSITION","ch":0,"pos":1.5708}*73F8)",
      R"({"v":2,"s":17,"t":"SET_POSITION"})",
      "# hello",
  };
  for (const std::string& line : lines) {
    Json0Decoder bytewise;
    Json0Decoder whole;
    const std::string a = feedAll(bytewise, line + "\n");
    const std::string b = testing::summarize(whole, whole.decodeLine(line.data(), line.size()));
    TEST_ASSERT_EQUAL_STRING(b.c_str(), a.c_str());
    // And with "\r\n".
    Json0Decoder crlf;
    TEST_ASSERT_EQUAL_STRING(b.c_str(), feedAll(crlf, line + "\r\n").c_str());
  }
}

void test_a_runaway_line_is_counted_once_then_resyncs() {
  Json0Decoder decoder;
  std::string got = feedAll(decoder, std::string(5000, 'x'));
  TEST_ASSERT_EQUAL_STRING("drop too_long", got.c_str());
  got = feedAll(decoder, "more junk\n" + frame(R"({"v":0,"s":2,"t":"HEARTBEAT"})"));
  TEST_ASSERT_EQUAL_STRING("msg HEARTBEAT s=2", got.c_str());
  TEST_ASSERT_EQUAL_UINT32(1, decoder.stats().droppedFor(DropReason::TooLong));

  // 518 bytes is the longest line the framer keeps; one more is too long.
  Json0Decoder edge;
  TEST_ASSERT_EQUAL_STRING("drop too_long", feedAll(edge, std::string(518, 'z') + "\n").c_str());
  TEST_ASSERT_EQUAL_STRING("drop framing", feedAll(edge, std::string(517, 'z') + "\n").c_str());
}

void test_debug_lines_and_line_ends() {
  Json0Decoder decoder;
  TEST_ASSERT_EQUAL_STRING("debug \"boot ok, fw 0.3.1\"\ndebug \"{\\x22v\\x22:0}\"",
                           feedAll(decoder, "# boot ok, fw 0.3.1\r\n#{\"v\":0}\n\n\r\n").c_str());
  TEST_ASSERT_EQUAL_UINT32(2, decoder.stats().debug);
  TEST_ASSERT_EQUAL_UINT32(0, decoder.stats().received);
  // Lowercase CRC digits are a framing error, not a CRC error.
  TEST_ASSERT_EQUAL_STRING(
      "drop framing", feedAll(decoder, "{\"v\":0,\"s\":17,\"t\":\"SET_POSITION\",\"ch\":0,"
                                       "\"pos\":1.5708}*73f9\n")
                          .c_str());
}

void test_decoded_fields() {
  Json0Decoder d;
  feedLine(d, frame(R"({"v":0,"s":65535,"t":"SET_POSITION","ch":3,"pos":-1,"vel_max":2.5,"ack":false})"));
  const SetPositionMessage& p = d.message().set_position;
  TEST_ASSERT_EQUAL_UINT16(65535, d.message().s);
  TEST_ASSERT_EQUAL_UINT8(3, p.ch);
  TEST_ASSERT_EQUAL_DOUBLE(-1.0, p.pos);
  TEST_ASSERT_TRUE(p.has_vel_max);
  TEST_ASSERT_EQUAL_DOUBLE(2.5, p.vel_max);
  TEST_ASSERT_FALSE(p.wantsAck());

  feedLine(d, frame(R"({"v":0,"s":4,"t":"SET_TELEMETRY","rate_hz":100,"fields":["pos","vel","err"]})"));
  const SetTelemetryMessage& t = d.message().set_telemetry;
  TEST_ASSERT_EQUAL_UINT32(100, t.rate_hz);
  TEST_ASSERT_EQUAL_UINT8(3, t.field_count);
  TEST_ASSERT_EQUAL(static_cast<int>(TelemetryField::Err), static_cast<int>(t.fields[2]));

  feedLine(d, frame(R"({"v":0,"s":5,"t":"STOP","mode":"hold"})"));
  TEST_ASSERT_FALSE(d.message().stop.ch.present);
  TEST_ASSERT_EQUAL(static_cast<int>(StopMode::Hold), static_cast<int>(d.message().stop.mode));

  feedLine(d, frame(R"({"v":0,"s":1,"t":"HELLO","host":"robotic_simulator 0.2","protocols":[1]})"));
  TEST_ASSERT_EQUAL_STRING("robotic_simulator 0.2", d.message().hello.host);
  TEST_ASSERT_FALSE(d.message().hello.lists_protocol_0);  // the device answers UNSUPPORTED_VERSION

  feedLine(d, frame(R"({"v":0,"s":6,"t":"ENABLE","ch":2})"));
  TEST_ASSERT_TRUE(d.message().enable.present);
  TEST_ASSERT_EQUAL_UINT8(2, d.message().enable.ch);
}

void test_driver_settings() {
  Json0Decoder d;
  TEST_ASSERT_EQUAL(
      static_cast<int>(DecodeEvent::Message),
      static_cast<int>(feedLine(
          d, frame(R"({"v":0,"s":3,"t":"CONFIGURE_JOINT","ch":1,"encoder":{"type":"as5047_spi","cpr":16384},"motor":{ "type" : "stepper_closed_loop", "steps_per_rev":200,"invert":true,"current":0.8},"limits":{"min":-6.28,"max":6.28,"vel":12.0,"acc":60.0},"pid":{"kp":2,"ki":0.5,"kd":0.05}})"))));
  const ConfigureJointMessage& c = d.message().configure_joint;
  TEST_ASSERT_EQUAL_UINT8(1, c.ch);
  TEST_ASSERT_EQUAL_DOUBLE(-6.28, c.limits.min);
  TEST_ASSERT_EQUAL_DOUBLE(60.0, c.limits.acc);
  TEST_ASSERT_TRUE(c.has_pid);
  TEST_ASSERT_FALSE(c.pid.has_i_max);
  TEST_ASSERT_EQUAL(static_cast<int>(StopMode::Decel), static_cast<int>(c.stop_mode));
  TEST_ASSERT_EQUAL_STRING(R"({"type":"as5047_spi","cpr":16384})", c.encoder());

  char type[32];
  int64_t cpr = 0;
  double current = 0;
  bool invert = false;
  TEST_ASSERT_TRUE(settingString(c.motor(), "type", type, sizeof(type)));
  TEST_ASSERT_EQUAL_STRING("stepper_closed_loop", type);
  TEST_ASSERT_TRUE(settingInt(c.encoder(), "cpr", &cpr));
  TEST_ASSERT_EQUAL_INT64(16384, cpr);
  TEST_ASSERT_TRUE(settingNumber(c.motor(), "current", &current));
  TEST_ASSERT_EQUAL_DOUBLE(0.8, current);
  TEST_ASSERT_TRUE(settingNumber(c.motor(), "steps_per_rev", &current));  // an int is a number
  TEST_ASSERT_TRUE(settingBool(c.motor(), "invert", &invert));
  TEST_ASSERT_TRUE(invert);
  TEST_ASSERT_FALSE(settingInt(c.motor(), "current", &cpr));  // 0.8 isn't an integer
  TEST_ASSERT_FALSE(settingString(c.motor(), "missing", type, sizeof(type)));
  TEST_ASSERT_FALSE(settingNumber(c.encoder(), "type", &current));
}

void test_a_dropped_line_keeps_s_and_t() {
  Json0Decoder d;
  TEST_ASSERT_EQUAL(static_cast<int>(DecodeEvent::Dropped),
                    static_cast<int>(feedLine(d, frame(R"({"v":3,"s":12,"t":"HELLO","host":"x"})"))));
  // Enough for a device to answer NACK UNSUPPORTED_VERSION with re=12.
  TEST_ASSERT_EQUAL(static_cast<int>(DropReason::Version), static_cast<int>(d.dropped().reason));
  TEST_ASSERT_TRUE(d.dropped().has_s);
  TEST_ASSERT_EQUAL_UINT16(12, d.dropped().s);
  TEST_ASSERT_EQUAL_STRING("HELLO", d.dropped().t);

  feedLine(d, frame(R"({"v":0,"s":true,"t":"STOP"})"));
  TEST_ASSERT_EQUAL(static_cast<int>(DropReason::Invalid), static_cast<int>(d.dropped().reason));
  TEST_ASSERT_FALSE(d.dropped().has_s);  // a bool is never echoed as re

  feedLine(d, R"({"v":0,"s":1,"t":"HEARTBEAT"}*0000)" "\n");
  TEST_ASSERT_EQUAL(static_cast<int>(DropReason::Crc), static_cast<int>(d.dropped().reason));
  TEST_ASSERT_FALSE(d.dropped().has_s);  // a bad CRC: the line isn't read at all
}

void test_a_message_copy_outlives_the_next_line() {
  Json0Decoder d;
  feedLine(d, frame(R"({"v":0,"s":9,"t":"CONFIGURE_JOINT","ch":0,"motor":{"type":"dc"},"encoder":{"cpr":4000},"limits":{"min":0,"max":1,"vel":1,"acc":1}})"));
  const HostMessage copy = d.message();  // what a device puts in its queue
  feedLine(d, frame(R"({"v":0,"s":10,"t":"CONFIGURE_JOINT","ch":1,"motor":{"type":"stepper"},"encoder":{"cpr":1},"limits":{"min":0,"max":1,"vel":1,"acc":1}})"));
  feedLine(d, "garbage that fills the line buffer\n");
  TEST_ASSERT_EQUAL_UINT16(9, copy.s);
  TEST_ASSERT_EQUAL_STRING(R"({"type":"dc"})", copy.configure_joint.motor());
  TEST_ASSERT_EQUAL_STRING(R"({"cpr":4000})", copy.configure_joint.encoder());
  printf("sizeof: Json0Decoder %zu, HostMessage %zu, Json0Encoder %zu bytes\n",
         sizeof(Json0Decoder), sizeof(HostMessage), sizeof(Json0Encoder));
}

void test_sequence_counter_wraps() {
  SequenceCounter counter(65534);
  TEST_ASSERT_EQUAL_UINT16(65534, counter.next());
  TEST_ASSERT_EQUAL_UINT16(65535, counter.next());
  TEST_ASSERT_EQUAL_UINT16(0, counter.next());
  TEST_ASSERT_EQUAL_UINT16(1, counter.next());
}

void test_encoder_lines_and_sequence_numbers() {
  Json0Encoder e(3);
  TEST_ASSERT_EQUAL_size_t(36, e.ack(3));
  TEST_ASSERT_EQUAL_STRING("{\"v\":0,\"s\":3,\"re\":3,\"t\":\"ACK\"}*7122\n", e.line());
  TEST_ASSERT_EQUAL_UINT16(3, e.lastSeq());
  e.nack(7, "CONFIG", nullptr);
  TEST_ASSERT_EQUAL_UINT16(4, e.lastSeq());
  checkLine(e.line(), e.length(), 4);
  TEST_ASSERT_NOT_NULL(strstr(e.line(), R"("code":"CONFIG","msg":"")"));

  Json0Encoder wrap(65535);
  wrap.ack(1);
  wrap.ack(2);
  TEST_ASSERT_EQUAL_UINT16(0, wrap.lastSeq());
}

void test_encoder_refuses_too_long_and_non_finite() {
  Json0Encoder e(10);
  const std::string long_msg(600, 'x');
  TEST_ASSERT_EQUAL_size_t(0, e.nack(1, "CONFIG", long_msg.c_str()));
  const double values[] = {1.0, NAN};
  Telemetry t{};
  t.values = values;
  t.rows = 1;
  t.cols = 2;
  TEST_ASSERT_EQUAL_size_t(0, e.telemetry(t));
  Feedback f{};
  f.pos = INFINITY;
  TEST_ASSERT_EQUAL_size_t(0, e.feedback(f));
  // Nothing was sent, so no sequence number was used.
  e.ack(1);
  TEST_ASSERT_EQUAL_UINT16(10, e.lastSeq());
}

void test_capabilities_span_lines() {
  static const char* const motor[] = {"stepper_closed_loop"};
  static const char* const encoder[] = {"quadrature", "as5047_spi"};
  static const char* const control[] = {"position", "velocity"};
  static const TelemetryField telemetry[] = {TelemetryField::Pos, TelemetryField::Vel,
                                             TelemetryField::Cur, TelemetryField::Err,
                                             TelemetryField::Out};
  ChannelCapabilities channels[7];
  for (uint8_t i = 0; i < 7; ++i) {
    channels[i] = {i, {motor, 1}, {encoder, 2}, {control, 2}, telemetry, 5, 1000};
  }
  Capabilities caps{};
  caps.re = 2;
  caps.channels = channels;
  caps.watchdog_ms = 250;
  caps.max_telemetry_hz = 500;

  for (uint8_t count : {0, 1, 2, 3, 4, 7}) {
    caps.channel_count = count;
    Json0Encoder e(100);
    size_t next = 0;
    size_t lines = 0;
    do {
      const size_t n = e.capabilities(caps, &next);
      TEST_ASSERT_NOT_EQUAL(0, n);
      checkLine(e.line(), n, static_cast<uint16_t>(100 + lines));
      const bool more = strstr(e.line(), "\"more\":true") != nullptr;
      TEST_ASSERT_EQUAL(next < count, more);  // "more" on every line but the last
      TEST_ASSERT_NOT_NULL(strstr(e.line(), "\"re\":2,"));
      testing::recordReply(e.line(), n);
      ++lines;
    } while (next < count);
    TEST_ASSERT_EQUAL_size_t(count, next);
    // Two channels like these fit in a line (ADR-0009); more need several lines.
    TEST_ASSERT_EQUAL_size_t(count <= 2 ? 1 : (count + 1) / 2, lines);
  }
}

void test_random_replies_are_valid_lines() {
  Rng rng{0x9E3779B97F4A7C15ull};
  Json0Encoder e(65000);
  static const char* const texts[] = {"", "esp32-stepper", "quote \" back\\slash",
                                      "tab\tnl\nctl\x01" "del\x7f", "caf\xC3\xA9 \xE2\x82\xAC",
                                      "emoji \xF0\x9F\x98\x80", "LIMIT"};
  static const char* const encodings[] = {"json0"};
  static const ChannelStatus status_channels[] = {
      {true, nullptr, true}, {false, "FOLLOWING_ERROR", false}, {true, "WATCHDOG", true}};
  double values[6 * 5];
  size_t lines = 0;
  for (int i = 0; i < 3000; ++i) {
    size_t n = 0;
    const uint16_t s = e.sequence().peek();
    switch (rng.below(7)) {
      case 0: {
        HelloAck m{};
        m.re = static_cast<uint16_t>(rng.next());
        m.device = texts[rng.below(7)];
        m.board = texts[rng.below(7)];
        m.fw = "0.1.0";
        m.uid = "A4CF12";
        m.channels = static_cast<uint16_t>(rng.below(9));
        m.encodings = {encodings, 1};
        n = e.helloAck(m);
        break;
      }
      case 1: {
        Status m{};
        m.re = static_cast<uint16_t>(rng.next());
        m.state = static_cast<DeviceState>(rng.below(4));
        m.channels = status_channels;
        m.channel_count = static_cast<uint8_t>(rng.below(4));
        m.uptime_ms = rng.next();
        m.has_vbus = rng.below(2) != 0;
        m.vbus = rng.number();
        n = e.status(m);
        break;
      }
      case 2:
        n = e.nack(static_cast<uint16_t>(rng.next()), texts[rng.below(7)], texts[rng.below(7)]);
        break;
      case 3: {
        Feedback m{};
        m.has_re = rng.below(2) != 0;
        m.re = static_cast<uint16_t>(rng.next());
        m.ch = static_cast<uint8_t>(rng.next());
        m.pos = rng.number();
        m.vel = rng.number();
        m.has_cur = rng.below(2) != 0;
        m.cur = rng.number();
        m.t_us = rng.next();
        n = e.feedback(m);
        break;
      }
      case 4: {
        Telemetry m{};
        m.t_us = rng.next() >> 20;
        m.rows = static_cast<uint8_t>(1 + rng.below(6));
        m.cols = static_cast<uint8_t>(1 + rng.below(5));
        for (size_t k = 0; k < sizeof(values) / sizeof(values[0]); ++k) values[k] = rng.number();
        m.values = values;
        n = e.telemetry(m);  // 6 x 5 arbitrary doubles may not fit: then n == 0
        break;
      }
      case 5: {
        Fault m{};
        m.has_ch = rng.below(2) != 0;
        m.ch = static_cast<uint8_t>(rng.next());
        m.code = "FOLLOWING_ERROR";
        m.msg = texts[rng.below(7)];
        n = e.fault(m);
        break;
      }
      default:
        n = e.ack(static_cast<uint16_t>(rng.next()));
    }
    if (n == 0) {
      TEST_ASSERT_EQUAL_UINT16(s, e.sequence().peek());  // nothing sent, no number used
      continue;
    }
    checkLine(e.line(), n, s);
    testing::recordReply(e.line(), n);
    ++lines;
  }
  printf("random replies: %zu valid lines\n", lines);
  TEST_ASSERT_GREATER_THAN_size_t(2500, lines);
}

// ---- SET_GAINS and the "gains" capability (P5-T9, ADR-0011) -------------------------

void test_set_gains_decoded_fields() {
  Json0Decoder d;
  TEST_ASSERT_EQUAL(static_cast<int>(DecodeEvent::Message),
                    static_cast<int>(feedLine(d, frame(R"({"v":0,"s":42,"t":"SET_GAINS","ch":1,)"
                                                       R"("gains":{"kp":12.5,"i_max":0,"kd":3}})"))));
  const HostMessage& m = d.message();
  TEST_ASSERT_EQUAL(static_cast<int>(HostType::SetGains), static_cast<int>(m.type));
  TEST_ASSERT_EQUAL_UINT16(42, m.s);
  const SetGainsMessage& g = m.set_gains;
  TEST_ASSERT_EQUAL_UINT8(1, g.ch);
  TEST_ASSERT_EQUAL_UINT8(3, g.total);
  TEST_ASSERT_EQUAL_UINT8(3, g.count);
  TEST_ASSERT_EQUAL_STRING("kp", g.gains[0].name);
  TEST_ASSERT_EQUAL_DOUBLE(12.5, g.gains[0].value);
  TEST_ASSERT_EQUAL_STRING("i_max", g.gains[1].name);
  TEST_ASSERT_EQUAL_DOUBLE(0.0, g.gains[1].value);
  TEST_ASSERT_EQUAL_STRING("kd", g.gains[2].name);  // unescaped
  TEST_ASSERT_EQUAL_UINT8(2, g.gains[2].name_len);
  TEST_ASSERT_FALSE(g.gains[2].cut);

  // A name of 23 bytes is kept whole; 24 is cut (and can't be a channel's name).
  feedLine(d, frame(R"({"v":0,"s":1,"t":"SET_GAINS","ch":0,"gains":{"abcdefghijklmnopqrstuvw":1,)"
                    R"("abcdefghijklmnopqrstuvwx":2}})"));
  TEST_ASSERT_EQUAL_UINT8(23, d.message().set_gains.gains[0].name_len);
  TEST_ASSERT_FALSE(d.message().set_gains.gains[0].cut);
  TEST_ASSERT_EQUAL_UINT8(23, d.message().set_gains.gains[1].name_len);
  TEST_ASSERT_TRUE(d.message().set_gains.gains[1].cut);

  // Ten entries: the first kMaxGains are kept, all are counted.
  std::string many = R"({"v":0,"s":2,"t":"SET_GAINS","ch":0,"gains":{)";
  for (int i = 0; i < 10; ++i) {
    many += (i ? ",\"g" : "\"g") + std::to_string(i) + "\":1";
  }
  feedLine(d, frame(many + "}}"));
  TEST_ASSERT_EQUAL_UINT8(10, d.message().set_gains.total);
  TEST_ASSERT_EQUAL_UINT8(kMaxGains, d.message().set_gains.count);

  // At least one entry, every value a number >= 0.
  const char* bad[] = {
      R"({"v":0,"s":3,"t":"SET_GAINS","ch":0,"gains":{}})",
      R"({"v":0,"s":3,"t":"SET_GAINS","ch":0,"gains":{"kp":-0.1}})",
      R"({"v":0,"s":3,"t":"SET_GAINS","ch":0,"gains":{"kp":true}})",
      R"({"v":0,"s":3,"t":"SET_GAINS","ch":0,"gains":{"kp":1e999}})",
      R"({"v":0,"s":3,"t":"SET_GAINS","ch":0})",
      R"({"v":0,"s":3,"t":"SET_GAINS","gains":{"kp":1}})",
  };
  for (const char* line : bad) {
    TEST_ASSERT_EQUAL_STRING_MESSAGE("drop invalid s=3 t=\"SET_GAINS\"",
                                     feedAll(d, frame(line)).c_str(), line);
  }
}

void test_capabilities_with_gains_span_lines() {
  static const char* const motor[] = {"stepper_closed_loop"};
  static const char* const encoder[] = {"quadrature", "as5047_spi"};
  static const char* const control[] = {"position", "velocity"};
  static const char* const gains[] = {"kp", "ki", "kd", "i_max"};
  static const char* const features[] = {"set_zero", "pid_tuning"};
  static const TelemetryField telemetry[] = {TelemetryField::Pos, TelemetryField::Vel,
                                             TelemetryField::Cur, TelemetryField::Err,
                                             TelemetryField::Out};
  ChannelCapabilities channels[7];
  for (uint8_t i = 0; i < 7; ++i) {
    channels[i] = {i, {motor, 1}, {encoder, 2}, {control, 2}, telemetry, 5, 1000, {gains, 4}};
  }
  Capabilities caps{};
  caps.re = 2;
  caps.channels = channels;
  caps.channel_count = 7;
  caps.watchdog_ms = 250;
  caps.max_telemetry_hz = 500;
  caps.features = {features, 2};
  Json0Encoder e(0);
  size_t next = 0;
  size_t lines = 0;
  do {
    const size_t n = e.capabilities(caps, &next);
    TEST_ASSERT_NOT_EQUAL(0, n);
    checkLine(e.line(), n, static_cast<uint16_t>(lines));
    TEST_ASSERT_NOT_NULL(
        strstr(e.line(), R"("max_rate_hz":1000,"gains":["kp","ki","kd","i_max"]})"));
    testing::recordReply(e.line(), n);
    ++lines;
  } while (next < 7);
  TEST_ASSERT_TRUE(lines >= 4);  // about two such channels per line

  // No gains: the field is left out, as before.
  channels[0].gains = {nullptr, 0};
  caps.channel_count = 1;
  next = 0;
  TEST_ASSERT_NOT_EQUAL(0, e.capabilities(caps, &next));
  TEST_ASSERT_NULL(strstr(e.line(), "gains"));
}
