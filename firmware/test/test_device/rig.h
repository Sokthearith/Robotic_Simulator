// Test rig for RoboSimDevice: an in-memory transport, a board with an
// injected clock and E-stop, SimAxis channels, and a parser for the device's
// output lines (CRC checked, JSON validated, fields read).
#pragma once

#include <stdint.h>

#include <memory>
#include <string>
#include <vector>

#include "RoboSimDevice.h"

namespace testing {

// ---- Board and transport ------------------------------------------------------------

/// A board with a settable clock and E-stop. It checks the threading
/// contract: the lock is never taken twice and always released.
struct FakeBoard : robosim::IBoard {
  uint64_t t_us = 1000000;  // not 0, so nothing relies on a zero start
  bool estop = false;
  int depth = 0;
  int max_depth = 0;
  uint32_t locks = 0;

  uint64_t micros() override { return t_us; }
  bool estopActive() override { return estop; }
  const char* uid() override { return "TEST0001"; }
  bool vbus(double* volts) override {
    *volts = 24.0;
    return true;
  }
  void lock() override {
    ++depth;
    ++locks;
    if (depth > max_depth) max_depth = depth;
  }
  void unlock() override { --depth; }
};

/// Bytes in from `in`, out to `out`. Every write must happen with the board
/// lock free (threading contract).
struct MemoryTransport : robosim::ITransport {
  explicit MemoryTransport(FakeBoard& b) : board(b) {}
  FakeBoard& board;
  std::string in;
  size_t in_pos = 0;
  std::string out;
  int writes_under_lock = 0;
  size_t chunk = 0;  // > 0: available() reports at most this many bytes at a time

  int available() override {
    const size_t left = in.size() - in_pos;
    return static_cast<int>(chunk != 0 && left > chunk ? chunk : left);
  }
  int read() override {
    return in_pos < in.size() ? static_cast<uint8_t>(in[in_pos++]) : -1;
  }
  size_t write(const uint8_t* data, size_t length) override {
    if (board.depth != 0) ++writes_under_lock;
    out.append(reinterpret_cast<const char*>(data), length);
    return length;
  }
};

// ---- Device output ------------------------------------------------------------------

struct StatusChannel {
  bool enabled = false;
  std::string fault;  // "" when none
  bool homed = false;
};

/// One device -> host line, parsed.
struct Reply {
  std::string line;     // with "*CRC\n"
  std::string payload;  // the JSON
  bool valid = false;   // CRC and JSON ok, "v" is 0
  std::string t;
  long s = -1;
  long re = -1;  // -1: absent
  long ch = -1;  // -1: absent
  std::string code, msg, state;
  bool more = false;
  // HELLO_ACK
  std::string device, board, fw, uid;
  long channel_count = -1;
  // CAPABILITIES
  std::vector<long> cap_channels;
  long watchdog_ms = -1, max_telemetry_hz = -1;
  std::vector<std::string> features;
  std::vector<std::vector<std::string>> cap_gains;  // per channel; empty: no "gains"
  // STATUS
  std::vector<StatusChannel> status;
  long uptime_ms = -1;
  bool has_vbus = false;
  double vbus = 0.0;
  // FEEDBACK, TELEMETRY
  double pos = 0.0, vel = 0.0, cur = 0.0;
  bool has_cur = false;
  long long t_us = -1;
  std::vector<std::vector<double>> d;
};

Reply parseReply(const std::string& line);

// ---- The rig ------------------------------------------------------------------------

constexpr size_t kMaxAxes = 8;

struct Rig {
  explicit Rig(size_t channels = 2, uint32_t watchdog_ms = 250, bool start = true,
               const robosim::ChannelInfo& info = robosim::ChannelInfo::defaults());

  FakeBoard board;
  MemoryTransport link{board};
  robosim::SimAxis axes[kMaxAxes];
  robosim::RoboSimDevice device{"test-device", "test-board", "0.0.1"};
  size_t channels;
  uint16_t next_s = 1;
  std::vector<Reply> replies;  // every line so far, in order
  size_t seen = 0;             // replies already returned by take()

  /// Queue a raw line (payload + "*CRC\n").
  void sendRaw(const std::string& payload);
  /// Queue {"v":0,"s":<next>,"t":"<type>"<fields>}; `fields` starts with ',' when set.
  uint16_t send(const char* type, const std::string& fields = "");
  /// One 1 ms step: the clock, the plant, controlTick, then poll().
  void tick();
  void run(int ms);
  /// poll() without moving the clock.
  void poll();
  /// Replies since the last take().
  std::vector<Reply> take();
  /// send() then poll(), and the replies to it.
  std::vector<Reply> request(const char* type, const std::string& fields = "");
  /// The one reply to a request (fails the test otherwise).
  Reply ask(const char* type, const std::string& fields = "");
  /// HELLO, CONFIGURE_JOINT is skipped: defaults; ENABLE all.
  void enableAll();
  /// RoboSimDevice::injectFault, then collect what it sent.
  bool inject(robosim::Fault code, int ch);

 private:
  void collect();
};

/// Count replies of type `t`.
size_t countType(const std::vector<Reply>& rs, const char* t);

}  // namespace testing
