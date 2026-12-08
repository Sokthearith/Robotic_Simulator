// The bin1 codec on its own: the doc's examples, switching, resync, fuzz.
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <unity.h>

#include <random>
#include <string>

#include "../test_protocol/summary.h"
#include "tests.h"

using namespace robosim::protocol;

namespace {

std::string bytes(std::initializer_list<int> list) {
  std::string out;
  for (int b : list) out += static_cast<char>(b);
  return out;
}

/// A v0 line with its CRC.
std::string v0Line(const std::string& payload) {
  char crc[8];
  snprintf(crc, sizeof(crc), "*%04X\n", crc16(payload.data(), payload.size()));
  return payload + crc;
}

std::string feedAll(Json0Decoder& d, const std::string& data) {
  return testing::decodeBytewise(d, data.data(), data.size());
}

/// A host frame from its parts (correct CRC, COBS, 0x00), as bin1.raw_frame().
std::string rawFrame(uint8_t type, uint16_t s, const std::string& payload, uint8_t ver = 1) {
  uint8_t frame[kMaxFrame + 8];
  frame[0] = ver;
  frame[1] = type;
  writeU16(frame + 2, s);
  memcpy(frame + 4, payload.data(), payload.size());
  const size_t body = 4 + payload.size();
  writeU16(frame + body, crc16(frame, body));
  uint8_t out[kMaxBlock + 8];
  const size_t n = cobsEncode(frame, body + 2, out);
  return std::string(reinterpret_cast<char*>(out), n) + std::string(1, '\0');
}

/// One frame the encoder built, checked and opened: its type id, s and payload.
struct Opened {
  uint8_t type = 0;
  uint16_t s = 0;
  std::string payload;
};

Opened open(const char* data, size_t n) {
  TEST_ASSERT_GREATER_THAN_size_t(1, n);
  TEST_ASSERT_EQUAL_UINT8(0, static_cast<uint8_t>(data[n - 1]));
  TEST_ASSERT_NULL(memchr(data, 0, n - 1));
  TEST_ASSERT_LESS_OR_EQUAL_size_t(kMaxBlock + 1, n);
  uint8_t frame[kMaxBlock];
  const long len = cobsDecode(reinterpret_cast<const uint8_t*>(data), n - 1, frame);
  TEST_ASSERT_GREATER_OR_EQUAL_INT32(static_cast<long>(kMinFrame), len);
  TEST_ASSERT_LESS_OR_EQUAL_INT32(static_cast<long>(kMaxFrame), len);
  const size_t body = static_cast<size_t>(len) - 2;
  TEST_ASSERT_EQUAL_HEX16(crc16(frame, body), readU16(frame + body));
  TEST_ASSERT_EQUAL_UINT8(1, frame[0]);
  Opened o;
  o.type = frame[1];
  o.s = readU16(frame + 2);
  o.payload.assign(reinterpret_cast<char*>(frame + 4), body - 4);
  return o;
}

}  // namespace

void test_doc_examples() {
  // DEVICE_PROTOCOL.md §8: HEARTBEAT s=5 on the wire.
  Bin1Decoder d;
  TEST_ASSERT_EQUAL_STRING("msg HEARTBEAT s=5",
                           feedAll(d, bytes({0x04, 0x01, 0x0B, 0x05, 0x03, 0x70, 0xFD, 0x00})).c_str());
  // TELEMETRY s=9, t_us=1203400, one row [1.2011, 3.95, 0.37]: 29 bytes.
  Bin1Encoder e(9);
  const double row[] = {1.2011, 3.95, 0.37};
  Telemetry t = {};
  t.t_us = 1203400;
  t.values = row;
  t.rows = 1;
  t.cols = 3;
  const std::string expected =
      bytes({0x04, 0x01, 0x87, 0x09, 0x04, 0xC8, 0x5C, 0x12, 0x01, 0x01, 0x01, 0x01, 0x10, 0x03, 0xA5,
             0xBD, 0x99, 0x3F, 0xCD, 0xCC, 0x7C, 0x40, 0xA4, 0x70, 0xBD, 0x3E, 0xFE, 0xDA, 0x00});
  TEST_ASSERT_EQUAL_size_t(29, e.telemetry(t));
  TEST_ASSERT_EQUAL_MEMORY(expected.data(), e.line(), 29);
  // The switch: SET_ENCODING s=7 in v0, the ACK in v0, then 0x00 + HEARTBEAT s=8 in bin1.
  Json0Decoder link;
  const std::string line = "{\"v\":0,\"s\":7,\"t\":\"SET_ENCODING\",\"encoding\":\"bin1\"}*0A07\n";
  TEST_ASSERT_EQUAL_STRING("msg SET_ENCODING s=7 encoding=\"bin1\"", feedAll(link, line).c_str());
  Json0Encoder reply(4);
  reply.ack(7);
  TEST_ASSERT_EQUAL_STRING("{\"v\":0,\"s\":4,\"re\":7,\"t\":\"ACK\"}*46E9\n", reply.line());
  link.setEncoding(Encoding::Bin1);
  TEST_ASSERT_EQUAL_STRING(
      "msg HEARTBEAT s=8",
      feedAll(link, bytes({0x00, 0x04, 0x01, 0x0B, 0x08, 0x03, 0x2C, 0x8B, 0x00})).c_str());
}

void test_switching_mid_stream_starts_empty() {
  Json0Decoder d;
  const std::string heartbeat = bytes({0x04, 0x01, 0x0B, 0x08, 0x03, 0x2C, 0x8B, 0x00});
  feedAll(d, "{\"v\":0,\"s\":1,\"t\":\"GET_");  // half a line ...
  d.setEncoding(Encoding::Bin1);              // ... is gone
  TEST_ASSERT_TRUE(d.encoding() == Encoding::Bin1);
  TEST_ASSERT_EQUAL_STRING("msg HEARTBEAT s=8", feedAll(d, heartbeat).c_str());
  feedAll(d, heartbeat.substr(0, 4));  // half a frame ...
  d.setEncoding(Encoding::Json0);      // ... is gone too
  TEST_ASSERT_EQUAL_STRING("msg GET_STATUS s=2",
                           feedAll(d, v0Line("{\"v\":0,\"s\":2,\"t\":\"GET_STATUS\"}")).c_str());
  TEST_ASSERT_EQUAL_UINT32(2, d.stats().received);
  // A v0 line on a bin1 link is junk until the next 0x00 (its frame is lost with it).
  d.setEncoding(Encoding::Bin1);
  const std::string got = feedAll(d, v0Line("{\"v\":0,\"s\":2,\"t\":\"GET_STATUS\"}") + heartbeat);
  TEST_ASSERT_EQUAL_STRING("drop cobs", got.c_str());
  TEST_ASSERT_EQUAL_STRING("msg HEARTBEAT s=8", feedAll(d, heartbeat).c_str());
}

void test_runaway_block_is_counted_once_then_resyncs() {
  Bin1Decoder d;
  const std::string junk(3000, '\x07');
  const std::string heartbeat = bytes({0x04, 0x01, 0x0B, 0x08, 0x03, 0x2C, 0x8B, 0x00});
  TEST_ASSERT_EQUAL_STRING("drop length\nmsg HEARTBEAT s=8",
                           feedAll(d, junk + std::string(1, '\0') + heartbeat).c_str());
  TEST_ASSERT_EQUAL_UINT32(1, d.stats().droppedFor(DropReason::Length));
  // 516 bytes without a 0x00 is a runaway, reported once, at the 516th.
  Bin1Decoder e;
  size_t events = 0;
  for (int i = 0; i < 1000; ++i) events += e.feed(0x07) != DecodeEvent::None;
  TEST_ASSERT_EQUAL_size_t(1, events);
  TEST_ASSERT_EQUAL_UINT32(1, e.stats().droppedFor(DropReason::Length));
  // A lone 0x00 is nothing; so is a runaway block's end.
  TEST_ASSERT_EQUAL_STRING("", feedAll(e, std::string(3, '\0')).c_str());
}

void test_random_bytes_only_drop_and_count() {
  std::mt19937 rng(20261208);
  for (int round = 0; round < 40; ++round) {
    Bin1Decoder d;
    size_t events = 0;
    const int zeros = static_cast<int>(rng() % 40) + 1;  // 1 in `zeros` bytes is 0x00
    for (int i = 0; i < 20000; ++i) {
      uint8_t b = static_cast<uint8_t>(rng());
      if (rng() % static_cast<unsigned>(zeros) == 0) b = 0;
      if (d.feed(b) != DecodeEvent::None) ++events;
    }
    uint32_t counted = d.stats().received;
    for (size_t r = 0; r < kDropReasonCount; ++r) counted += d.stats().dropped[r];
    TEST_ASSERT_EQUAL_UINT32(events, counted);
  }
}

void test_random_replies_are_valid_frames() {
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> value(-100.0, 100.0);
  Bin1Encoder e(65530);  // wraps
  uint16_t s = 65530;
  static const char* const kCodes[] = {"LIMIT", "WATCHDOG", "CONFIG", "INVALID"};
  for (int i = 0; i < 2000; ++i) {
    size_t n = 0;
    uint8_t type = 0;
    switch (rng() % 6) {
      case 0: {
        n = e.ack(static_cast<uint16_t>(rng()));
        type = kTypeAck;
        break;
      }
      case 1: {
        n = e.nack(static_cast<uint16_t>(rng()), kCodes[rng() % 4], "a message \"quoted\" \xc3\xa9");
        type = kTypeNack;
        break;
      }
      case 2: {
        double values[7 * 5];
        for (double& v : values) v = value(rng);
        Telemetry t = {};
        t.t_us = (static_cast<uint64_t>(rng()) << 20) | rng();
        t.values = values;
        t.rows = static_cast<uint8_t>(1 + rng() % 7);
        t.cols = static_cast<uint8_t>(1 + rng() % 5);
        n = e.telemetry(t);
        type = kTypeTelemetry;
        TEST_ASSERT_TRUE(n <= cobsMaxEncodedSize(4 + 9 + 4u * t.rows * t.cols + 2) + 1);
        if (n != 0) {
          const Opened o = open(e.line(), n);
          TEST_ASSERT_EQUAL_size_t(9 + 4u * t.rows * t.cols, o.payload.size());
          TEST_ASSERT_EQUAL_UINT8(t.cols, static_cast<uint8_t>(o.payload[8]));
          float first;
          memcpy(&first, o.payload.data() + 9, 4);
          TEST_ASSERT_EQUAL_FLOAT(static_cast<float>(values[0]), first);
        }
        break;
      }
      case 3: {
        Feedback f = {};
        f.ch = static_cast<uint8_t>(rng() % 7);
        f.pos = value(rng);
        f.vel = value(rng);
        f.has_cur = rng() % 2;
        f.cur = value(rng);
        f.t_us = rng();
        f.has_re = rng() % 2;
        f.re = static_cast<uint16_t>(rng());
        n = e.feedback(f);
        type = kTypeFeedback;
        break;
      }
      case 4: {
        Fault f = {};
        f.has_ch = rng() % 2;
        f.ch = static_cast<uint8_t>(rng() % 7);
        f.code = kCodes[rng() % 4];
        f.msg = "no message for 250 ms";
        n = e.fault(f);
        type = kTypeFault;
        break;
      }
      default: {
        ChannelStatus rows[3] = {{true, nullptr, false}, {false, "LIMIT", true}, {true, nullptr, true}};
        Status st = {};
        st.re = static_cast<uint16_t>(rng());
        st.state = DeviceState::Enabled;
        st.channels = rows;
        st.channel_count = static_cast<uint8_t>(rng() % 4);
        st.uptime_ms = rng();
        st.has_vbus = rng() % 2;
        st.vbus = value(rng);
        n = e.status(st);
        type = kTypeStatus;
        break;
      }
    }
    TEST_ASSERT_NOT_EQUAL(0, n);
    const Opened o = open(e.line(), n);
    TEST_ASSERT_EQUAL_UINT8(type, o.type);
    TEST_ASSERT_EQUAL_UINT16(s, o.s);
    TEST_ASSERT_EQUAL_UINT16(s, e.lastSeq());
    ++s;
    if (type != kTypeAck && type != kTypeTelemetry) {
      // The v0 JSON object without "v", "s" and "t".
      TEST_ASSERT_EQUAL_CHAR('{', o.payload[0]);
      TEST_ASSERT_EQUAL(std::string::npos, o.payload.find("\"v\":"));
      TEST_ASSERT_EQUAL(std::string::npos, o.payload.find("\"t\":"));
    }
    testing::recordFrame(e.line(), n);
  }
}

void test_encoder_refuses_what_python_refuses() {
  Bin1Encoder e(10);
  const double nan_row[] = {1.0, NAN};
  const double big_row[] = {1.0, 1e39};
  const double edge_row[] = {3.4028235e38, -3.4028235e38};          // round to +-FLT_MAX
  const double over_row[] = {3.4028235677973366e38, 0.0};          // half a unit past: infinity
  Telemetry t = {};
  t.t_us = 1;
  t.rows = 1;
  t.cols = 2;
  t.values = nan_row;
  TEST_ASSERT_EQUAL_size_t(0, e.telemetry(t));
  t.values = big_row;
  TEST_ASSERT_EQUAL_size_t(0, e.telemetry(t));
  t.values = over_row;
  TEST_ASSERT_EQUAL_size_t(0, e.telemetry(t));
  t.cols = 0;  // rows without values
  TEST_ASSERT_EQUAL_size_t(0, e.telemetry(t));
  TEST_ASSERT_EQUAL_UINT16(10, e.sequence().peek());  // nothing sent, no number used
  t.cols = 2;
  t.values = edge_row;
  TEST_ASSERT_NOT_EQUAL(0, e.telemetry(t));
  t.rows = 0;  // no channels: n = 0, no values
  const size_t n = e.telemetry(t);
  TEST_ASSERT_EQUAL_size_t(4 + 9 + 2 + 2, n);  // + 1 COBS byte, + the 0x00
  const Opened o = open(e.line(), n);
  TEST_ASSERT_EQUAL_UINT8(0, static_cast<uint8_t>(o.payload[8]));
  // NaN in a JSON message: refused, as in v0.
  Feedback f = {};
  f.pos = NAN;
  TEST_ASSERT_EQUAL_size_t(0, e.feedback(f));
  // A message that doesn't fit 512 bytes.
  std::string long_msg(600, 'x');
  TEST_ASSERT_EQUAL_size_t(0, e.nack(1, "CONFIG", long_msg.c_str()));
  std::string fits(512 - 6 - strlen("{\"re\":1,\"code\":\"CONFIG\",\"msg\":\"\"}"), 'x');
  TEST_ASSERT_NOT_EQUAL(0, e.nack(1, "CONFIG", fits.c_str()));
  fits += 'x';
  TEST_ASSERT_EQUAL_size_t(0, e.nack(1, "CONFIG", fits.c_str()));
}

void test_dropped_frames_keep_s_and_t() {
  Bin1Decoder d;
  TEST_ASSERT_EQUAL_STRING("drop version s=40 t=\"GET_STATUS\"",
                           feedAll(d, rawFrame(0x03, 40, "{}", 2)).c_str());
  TEST_ASSERT_EQUAL_STRING("drop unknown_type s=41 t=\"ACK\"",
                           feedAll(d, rawFrame(0x84, 41, "\x01\x00")).c_str());
  TEST_ASSERT_EQUAL_STRING("drop unknown_type s=42", feedAll(d, rawFrame(0x7F, 42, "{}")).c_str());
  TEST_ASSERT_EQUAL_STRING("drop invalid s=43 t=\"SET_TELEMETRY\"",
                           feedAll(d, rawFrame(0x0A, 43, "{}")).c_str());
  TEST_ASSERT_EQUAL_STRING("drop length s=44 t=\"STOP\"",
                           feedAll(d, rawFrame(0x0C, 44, std::string(2, '\0'))).c_str());
  TEST_ASSERT_EQUAL_STRING("drop invalid s=45 t=\"GET_STATUS\"",
                           feedAll(d, rawFrame(0x03, 45, "{\"s\":45}")).c_str());
  std::string flipped = rawFrame(0x03, 46, "{}");
  flipped[5] ^= 0x01;
  TEST_ASSERT_EQUAL_STRING("drop crc", feedAll(d, flipped).c_str());
  TEST_ASSERT_EQUAL_STRING("msg STOP s=47 ch=3 mode=hold",
                           feedAll(d, rawFrame(0x0C, 47, bytes({0x01, 0x03, 0x01}))).c_str());
  TEST_ASSERT_EQUAL_STRING("msg SET_ENCODING s=48 encoding=\"json0\"",
                           feedAll(d, rawFrame(0x10, 48, "{\"encoding\":\"json0\"}")).c_str());
}
