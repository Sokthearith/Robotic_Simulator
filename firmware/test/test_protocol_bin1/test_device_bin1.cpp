// RoboSimDevice speaking bin1 (ADR-0020, DEVICE_PROTOCOL.md §8 "Switching"):
// SET_ENCODING, STOP / E-stop / watchdog the same as in v0, and the ways back
// to v0. The conformance suite runs the rest in both encodings against the
// PC build (backend/tests/test_firmware_native.py, test_firmware_bin1.py).
#include <stdio.h>
#include <string.h>
#include <unity.h>

#include <memory>
#include <string>
#include <vector>

#include "RoboSimDevice.h"
#include "tests.h"

using namespace robosim;
using namespace robosim::protocol;

namespace {

struct Board : IBoard {
  uint64_t t_us = 1000000;
  bool estop = false;
  uint64_t micros() override { return t_us; }
  bool estopActive() override { return estop; }
  const char* uid() override { return "TEST0001"; }
};

/// In-memory bytes, with a TCP-like client counter.
struct Link : ITransport {
  std::string in;
  size_t in_pos = 0;
  std::string out;
  uint32_t client_count = 0;
  int available() override { return static_cast<int>(in.size() - in_pos); }
  int read() override { return in_pos < in.size() ? static_cast<uint8_t>(in[in_pos++]) : -1; }
  size_t write(const uint8_t* data, size_t length) override {
    out.append(reinterpret_cast<const char*>(data), length);
    return length;
  }
  uint32_t clients() const override { return client_count; }
};

/// One reply frame, opened: type id, s, payload.
struct Frame {
  uint8_t type = 0;
  uint16_t s = 0;
  std::string payload;
  uint16_t ackRe() const { return readU16(reinterpret_cast<const uint8_t*>(payload.data())); }
  bool has(const std::string& text) const { return payload.find(text) != std::string::npos; }
};

struct Rig {
  Board board;
  Link link;
  SimAxis axes[2];
  RoboSimDevice device{"test-device", "test-board", "0.0.1"};
  uint16_t s = 1;

  Rig() {
    for (SimAxis& a : axes) TEST_ASSERT_TRUE(device.addChannel(a.channel));
    device.setWatchdogMs(250);
    TEST_ASSERT_TRUE(device.begin(link, board));
  }

  std::string line(const char* type, const std::string& fields = "") {
    const std::string payload = "{\"v\":0,\"s\":" + std::to_string(s++) + ",\"t\":\"" + type +
                                "\"" + fields + "}";
    char crc[8];
    snprintf(crc, sizeof(crc), "*%04X\n", crc16(payload.data(), payload.size()));
    return payload + crc;
  }
  std::string frame(uint8_t type, const std::string& payload, uint8_t ver = 1) {
    uint8_t f[kMaxFrame + 8];
    f[0] = ver;
    f[1] = type;
    writeU16(f + 2, s++);
    memcpy(f + 4, payload.data(), payload.size());
    const size_t body = 4 + payload.size();
    writeU16(f + body, crc16(f, body));
    uint8_t out[kMaxBlock + 8];
    const size_t n = cobsEncode(f, body + 2, out);
    return std::string(reinterpret_cast<char*>(out), n) + std::string(1, '\0');
  }
  void tick(int ms = 1) {
    for (int i = 0; i < ms; ++i) {
      board.t_us += 1000;
      for (SimAxis& a : axes) a.motor.step(0.001f);
      device.controlTick(0.001f);
      device.poll();
    }
  }
  void send(const std::string& bytes) {
    link.in += bytes;
    device.poll();
  }
  /// The v0 lines written so far (and forget them).
  std::vector<std::string> lines() {
    std::vector<std::string> out;
    size_t start = 0;
    for (size_t nl; (nl = link.out.find('\n', start)) != std::string::npos; start = nl + 1) {
      out.push_back(link.out.substr(start, nl + 1 - start));
    }
    TEST_ASSERT_EQUAL_size_t_MESSAGE(link.out.size(), start, "a partial line");
    link.out.clear();
    return out;
  }
  /// The bin1 frames written so far (and forget them).
  std::vector<Frame> frames() {
    std::vector<Frame> out;
    size_t start = 0;
    for (size_t z; (z = link.out.find('\0', start)) != std::string::npos; start = z + 1) {
      uint8_t f[kMaxBlock];
      const long n = cobsDecode(reinterpret_cast<const uint8_t*>(link.out.data()) + start,
                                z - start, f);
      TEST_ASSERT_GREATER_OR_EQUAL_INT32(static_cast<long>(kMinFrame), n);
      const size_t body = static_cast<size_t>(n) - 2;
      TEST_ASSERT_EQUAL_HEX16(crc16(f, body), readU16(f + body));
      TEST_ASSERT_EQUAL_UINT8(1, f[0]);
      Frame fr;
      fr.type = f[1];
      fr.s = readU16(f + 2);
      fr.payload.assign(reinterpret_cast<char*>(f + 4), body - 4);
      testing::recordFrame(link.out.data() + start, z + 1 - start);
      out.push_back(fr);
    }
    link.out.erase(0, start);
    return out;
  }
  /// SET_ENCODING bin1 in v0: the ACK comes in v0, then the device speaks bin1.
  void toBin1() {
    const uint16_t sent = s;
    send(line("SET_ENCODING", ",\"encoding\":\"bin1\""));
    const std::vector<std::string> ls = lines();
    TEST_ASSERT_EQUAL_size_t(1, ls.size());
    TEST_ASSERT_EQUAL_STRING(("{\"v\":0,\"s\":" + std::to_string(device.stats().sent - 1) +
                              ",\"re\":" + std::to_string(sent) + ",\"t\":\"ACK\"}")
                                 .c_str(),
                             ls[0].substr(0, ls[0].find('*')).c_str());
    TEST_ASSERT_TRUE(device.encoding() == Encoding::Bin1);
  }
};

std::string f64(double x) {
  std::string out(8, '\0');
  memcpy(&out[0], &x, 8);
  return out;
}

std::string bytes(std::initializer_list<int> list) {
  std::string out;
  for (int b : list) out += static_cast<char>(b);
  return out;
}

}  // namespace

void test_hello_ack_lists_bin1() {
  Rig rig;
  rig.send(rig.line("HELLO", ",\"host\":\"t\",\"protocols\":[0]"));
  const auto ls = rig.lines();
  TEST_ASSERT_EQUAL_size_t(1, ls.size());
  TEST_ASSERT_NOT_EQUAL(std::string::npos, ls[0].find("\"encodings\":[\"json0\",\"bin1\"]"));
  TEST_ASSERT_TRUE(rig.device.encoding() == Encoding::Json0);
}

void test_set_encoding_acks_in_v0_then_speaks_bin1() {
  Rig rig;
  // The SET_ENCODING line and the first bin1 frame (after the host's extra
  // 0x00) in one read: the bytes after it are read in bin1.
  const uint16_t first = rig.s;
  std::string data = rig.line("SET_ENCODING", ",\"encoding\":\"bin1\"");
  data += std::string(1, '\0') + rig.frame(0x03, "{}");  // GET_STATUS
  rig.send(data);
  const std::string out = rig.link.out;
  const size_t nl = out.find('\n');
  TEST_ASSERT_NOT_EQUAL(std::string::npos, nl);
  TEST_ASSERT_NOT_EQUAL(std::string::npos,
                        out.substr(0, nl).find(",\"re\":" + std::to_string(first) + ",\"t\":\"ACK\""));
  rig.link.out.erase(0, nl + 1);
  const auto fs = rig.frames();
  TEST_ASSERT_EQUAL_size_t(1, fs.size());
  TEST_ASSERT_EQUAL_HEX8(kTypeStatus, fs[0].type);
  TEST_ASSERT_TRUE(fs[0].has("{\"re\":" + std::to_string(first + 1) + ",\"state\":\"idle\""));
  TEST_ASSERT_TRUE(rig.device.encoding() == Encoding::Bin1);
  // HELLO in bin1 is answered in bin1 and keeps the encoding.
  rig.send(rig.frame(0x01, "{\"host\":\"t\",\"protocols\":[0]}"));
  const auto hello = rig.frames();
  TEST_ASSERT_EQUAL_size_t(1, hello.size());
  TEST_ASSERT_EQUAL_HEX8(kTypeHelloAck, hello[0].type);
  TEST_ASSERT_TRUE(hello[0].has("\"encodings\":[\"json0\",\"bin1\"]"));
  TEST_ASSERT_TRUE(rig.device.encoding() == Encoding::Bin1);
}

void test_set_encoding_refused_keeps_v0() {
  Rig rig;
  for (const char* name : {"bin2", "BIN1", "bin1 ", "json0json0json0json0", "bin1\\u0000"}) {
    rig.send(rig.line("SET_ENCODING", std::string(",\"encoding\":\"") + name + "\""));
    const auto ls = rig.lines();
    TEST_ASSERT_EQUAL_size_t_MESSAGE(1, ls.size(), name);
    TEST_ASSERT_NOT_EQUAL_MESSAGE(std::string::npos, ls[0].find("\"code\":\"CONFIG\""), name);
    TEST_ASSERT_TRUE(rig.device.encoding() == Encoding::Json0);
  }
  // json0 while in json0: ACK, nothing changes.
  rig.send(rig.line("SET_ENCODING", ",\"encoding\":\"json0\""));
  const auto ls = rig.lines();
  TEST_ASSERT_EQUAL_size_t(1, ls.size());
  TEST_ASSERT_NOT_EQUAL(std::string::npos, ls[0].find("\"t\":\"ACK\""));
  TEST_ASSERT_TRUE(rig.device.encoding() == Encoding::Json0);
  // Malformed: NACK INVALID, as any v0 message.
  rig.send(rig.line("SET_ENCODING", ",\"encoding\":\"\""));
  TEST_ASSERT_NOT_EQUAL(std::string::npos, rig.lines()[0].find("\"code\":\"INVALID\""));
}

void test_set_encoding_json0_goes_back_after_a_bin1_ack() {
  Rig rig;
  rig.toBin1();
  const uint16_t sent = rig.s;
  rig.send(rig.frame(0x10, "{\"encoding\":\"json0\"}"));
  const auto fs = rig.frames();
  TEST_ASSERT_EQUAL_size_t(1, fs.size());
  TEST_ASSERT_EQUAL_HEX8(kTypeAck, fs[0].type);
  TEST_ASSERT_EQUAL_UINT16(sent, fs[0].ackRe());
  TEST_ASSERT_TRUE(rig.device.encoding() == Encoding::Json0);
  rig.send(rig.line("GET_STATUS"));
  const auto ls = rig.lines();
  TEST_ASSERT_EQUAL_size_t(1, ls.size());
  TEST_ASSERT_NOT_EQUAL(std::string::npos, ls[0].find("\"t\":\"STATUS\""));
}

void test_stop_and_estop_in_bin1() {
  Rig rig;
  rig.toBin1();
  rig.send(rig.frame(0x05, "{}"));                           // ENABLE
  rig.send(rig.frame(0x08, bytes({1, 0}) + f64(2.0)));       // SET_VELOCITY ch 1, 2 rad/s
  auto fs = rig.frames();
  TEST_ASSERT_EQUAL_size_t(2, fs.size());
  TEST_ASSERT_EQUAL_HEX8(kTypeAck, fs[1].type);
  rig.tick(100);
  TEST_ASSERT_TRUE(rig.axes[1].channel.state().enabled);
  TEST_ASSERT_GREATER_THAN_FLOAT(0.05f, rig.axes[1].channel.telemetry(Signal::Position));
  const uint16_t stop = rig.s;
  rig.send(rig.frame(0x0C, bytes({0, 0, 2})));  // STOP, every channel, disable
  fs = rig.frames();
  TEST_ASSERT_EQUAL_size_t(1, fs.size());
  TEST_ASSERT_EQUAL_HEX8(kTypeAck, fs[0].type);
  TEST_ASSERT_EQUAL_UINT16(stop, fs[0].ackRe());
  TEST_ASSERT_FALSE(rig.axes[0].channel.state().enabled);
  TEST_ASSERT_FALSE(rig.axes[1].channel.state().enabled);
  // The E-stop input: FAULT ESTOP, a JSON frame, as in v0; ENABLE refused.
  rig.board.estop = true;
  rig.tick();
  fs = rig.frames();
  TEST_ASSERT_EQUAL_size_t(1, fs.size());
  TEST_ASSERT_EQUAL_HEX8(kTypeFault, fs[0].type);
  TEST_ASSERT_TRUE(fs[0].has("\"code\":\"ESTOP\""));
  rig.send(rig.frame(0x05, "{}"));
  fs = rig.frames();
  TEST_ASSERT_EQUAL_HEX8(kTypeNack, fs[0].type);
  TEST_ASSERT_TRUE(fs[0].has("\"code\":\"ESTOP\""));
}

void test_stop_goes_first_in_bin1() {
  Rig rig;
  rig.toBin1();
  rig.send(rig.frame(0x05, "{}"));
  rig.frames();
  std::string burst;
  for (int i = 0; i < 3; ++i) burst += rig.frame(0x07, bytes({0, 0}) + f64(0.5) + f64(0.0));
  const uint16_t stop = rig.s;
  burst += rig.frame(0x0C, bytes({1, 0, 0}));  // STOP ch 0, decel
  rig.send(burst);
  const auto fs = rig.frames();
  TEST_ASSERT_EQUAL_size_t(4, fs.size());
  TEST_ASSERT_EQUAL_HEX8(kTypeAck, fs[0].type);
  TEST_ASSERT_EQUAL_UINT16(stop, fs[0].ackRe());
  for (size_t i = 1; i < 4; ++i) {
    TEST_ASSERT_EQUAL_HEX8(kTypeNack, fs[i].type);
    TEST_ASSERT_TRUE(fs[i].has("\"code\":\"STOPPED\""));
  }
}

void test_watchdog_in_bin1_returns_to_v0() {
  Rig rig;
  rig.toBin1();
  rig.send(rig.frame(0x05, "{}"));
  rig.frames();
  rig.tick(249);
  TEST_ASSERT_EQUAL_size_t(0, rig.link.out.size());
  rig.tick(2);
  // FAULT WATCHDOG in bin1, then a lone '\n', then v0.
  const size_t z = rig.link.out.find('\0');
  TEST_ASSERT_NOT_EQUAL(std::string::npos, z);
  TEST_ASSERT_EQUAL_STRING("\n", rig.link.out.substr(z + 1).c_str());
  rig.link.out.erase(z + 1);
  const auto fs = rig.frames();
  TEST_ASSERT_EQUAL_size_t(1, fs.size());
  TEST_ASSERT_EQUAL_HEX8(kTypeFault, fs[0].type);
  TEST_ASSERT_TRUE(fs[0].has("\"code\":\"WATCHDOG\""));
  TEST_ASSERT_TRUE(rig.device.encoding() == Encoding::Json0);
  TEST_ASSERT_TRUE(rig.axes[0].channel.state().fault == robosim::Fault::Watchdog);
  TEST_ASSERT_TRUE(rig.axes[1].channel.state().fault == robosim::Fault::Watchdog);
  TEST_ASSERT_EQUAL_UINT32(1, rig.device.stats().watchdog);
  // A host still in bin1 sends one more frame: junk to v0, no reply. Then a
  // new v0 session (the host's '\n' first, as it does after the fault).
  rig.send(rig.frame(0x0B, ""));
  rig.send("\n" + rig.line("HELLO", ",\"host\":\"t\",\"protocols\":[0]"));
  const auto ls = rig.lines();
  TEST_ASSERT_EQUAL_size_t(1, ls.size());
  TEST_ASSERT_NOT_EQUAL(std::string::npos, ls[0].find("\"t\":\"HELLO_ACK\""));
}

void test_new_tcp_client_starts_in_v0() {
  Rig rig;
  rig.toBin1();
  rig.send(rig.frame(0x0B, std::string()));
  TEST_ASSERT_EQUAL_size_t(0, rig.frames().size());
  rig.send(std::string(5, '\x07'));  // the old client left half a frame
  rig.link.client_count = 1;         // ... and a new one connected
  rig.send(rig.line("HELLO", ",\"host\":\"t\",\"protocols\":[0]"));
  TEST_ASSERT_TRUE(rig.device.encoding() == Encoding::Json0);
  const auto ls = rig.lines();
  TEST_ASSERT_EQUAL_size_t(1, ls.size());
  TEST_ASSERT_NOT_EQUAL(std::string::npos, ls[0].find("\"t\":\"HELLO_ACK\""));
}

void test_telemetry_frames_in_bin1() {
  Rig rig;
  rig.toBin1();
  rig.send(rig.frame(0x0A, "{\"rate_hz\":500,\"fields\":[\"pos\",\"vel\",\"err\"]}"));
  TEST_ASSERT_EQUAL_HEX8(kTypeAck, rig.frames()[0].type);
  rig.tick(100);
  const auto fs = rig.frames();
  TEST_ASSERT_INT_WITHIN(1, 50, static_cast<int>(fs.size()));
  for (const Frame& f : fs) {
    TEST_ASSERT_EQUAL_HEX8(kTypeTelemetry, f.type);
    TEST_ASSERT_EQUAL_size_t(9 + 4 * 2 * 3, f.payload.size());  // 41 bytes on the wire
    TEST_ASSERT_EQUAL_UINT8(3, static_cast<uint8_t>(f.payload[8]));
  }
  // 2 channels x 3 fields at 500 Hz: 41 bytes a frame, 22 % of 921,600 baud.
  rig.send(rig.frame(0x0B, ""));  // keep the watchdog quiet
  rig.tick(2);
  const std::string wire = rig.link.out;
  const size_t z = wire.find('\0');
  TEST_ASSERT_EQUAL_size_t(41, z + 1);
}

void test_bad_frames_answered_like_v0() {
  Rig rig;
  rig.toBin1();
  const uint16_t s = rig.s;
  rig.send(rig.frame(0x03, "{}", 2));                        // another version
  rig.send(rig.frame(0x7F, "{}"));                           // no such type
  rig.send(rig.frame(0x0A, "{}"));                           // SET_TELEMETRY without fields
  rig.send(rig.frame(0x07, bytes({0, 0}) + f64(0.5)));       // SET_POSITION too short
  std::string flipped = rig.frame(0x03, "{}");
  flipped[5] ^= 0x01;
  rig.send(flipped);                                         // bad CRC: no reply
  const auto fs = rig.frames();
  TEST_ASSERT_EQUAL_size_t(3, fs.size());
  const char* codes[] = {"UNSUPPORTED_VERSION", "UNKNOWN_TYPE", "INVALID"};
  for (size_t i = 0; i < 3; ++i) {
    TEST_ASSERT_EQUAL_HEX8(kTypeNack, fs[i].type);
    TEST_ASSERT_TRUE(fs[i].has("{\"re\":" + std::to_string(s + i) + ",\"code\":\"" + codes[i] + "\""));
  }
  const DecoderStats& st = rig.device.decoderStats();
  TEST_ASSERT_EQUAL_UINT32(1, st.droppedFor(DropReason::Length));
  TEST_ASSERT_EQUAL_UINT32(1, st.droppedFor(DropReason::Crc));
}
