// RoboSimDevice (P3-T3): `pio test -e native -d firmware -f test_device`.
//
// Every row of DEVICE_PROTOCOL.md §5 and every NACK code of §6 has a test
// here, plus the acceptance of PLAN-phase-3.md Step 2. The device runs over
// an in-memory transport with an injected clock and SimAxis channels; its
// output is checked line by line (CRC, JSON, fields).
//
// Set ROBOSIM_REPLIES_FILE=<path> to also write every line the device sent;
// `python tools/make_protocol_vectors.py --verify <path>` then checks that the
// Python codec decodes each one unchanged.
#include <unity.h>

#include <cmath>
#include <cstdio>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "rig.h"

using namespace robosim;
using testing::countType;
using testing::Reply;
using testing::Rig;

namespace {

const char* kHello = ",\"host\":\"test\",\"protocols\":[0]";

std::unique_ptr<Rig> makeRig(size_t channels = 2, uint32_t watchdog_ms = 250) {
  return std::unique_ptr<Rig>(new Rig(channels, watchdog_ms));
}

std::string setPosition(int ch, double pos, const char* extra = "") {
  char buf[96];
  snprintf(buf, sizeof(buf), ",\"ch\":%d,\"pos\":%.4f%s", ch, pos, extra);
  return buf;
}

std::string configure(int ch, const char* motor, const char* stop_mode) {
  char buf[256];
  snprintf(buf, sizeof(buf),
           ",\"ch\":%d,\"motor\":{\"type\":\"%s\",\"microsteps\":16},"
           "\"encoder\":{\"type\":\"quadrature\",\"cpr\":4000},"
           "\"limits\":{\"min\":-1.5,\"max\":1.5,\"vel\":3.0,\"acc\":20.0},"
           "\"pid\":{\"kp\":40.0,\"ki\":0.0,\"kd\":0.0},\"stop_mode\":\"%s\"",
           ch, motor, stop_mode);
  return buf;
}

void assertNack(const Reply& r, const char* code) {
  TEST_ASSERT_EQUAL_STRING("NACK", r.t.c_str());
  TEST_ASSERT_EQUAL_STRING(code, r.code.c_str());
  TEST_ASSERT_TRUE(r.re >= 0);
}

void assertAck(const Reply& r) {
  TEST_ASSERT_EQUAL_STRING_MESSAGE("ACK", r.t.c_str(), r.line.c_str());
}

/// Run `ms` milliseconds, with a HEARTBEAT every `every` ms so the watchdog stays quiet.
void runWithHeartbeats(Rig& rig, int ms, int every = 50) {
  for (int i = 0; i < ms; ++i) {
    if (i % every == 0) rig.send("HEARTBEAT");
    rig.tick();
  }
}

}  // namespace

void setUp() {}
void tearDown() {}

// ---- Handshake and identity ---------------------------------------------------------

void test_hello_ack() {
  auto rig = makeRig(3);
  const Reply r = rig->ask("HELLO", kHello);
  TEST_ASSERT_EQUAL_STRING("HELLO_ACK", r.t.c_str());
  TEST_ASSERT_EQUAL_STRING("test-device", r.device.c_str());
  TEST_ASSERT_EQUAL_STRING("test-board", r.board.c_str());
  TEST_ASSERT_EQUAL_STRING("0.0.1", r.fw.c_str());
  TEST_ASSERT_EQUAL_STRING("TEST0001", r.uid.c_str());
  TEST_ASSERT_EQUAL(3, r.channel_count);
  TEST_ASSERT_NOT_EQUAL(std::string::npos, r.payload.find("\"protocol\":0"));
#if ROBOSIM_BIN1  // binary protocol v1 (ADR-0020) is built in by default
  TEST_ASSERT_NOT_EQUAL(std::string::npos, r.payload.find("\"encodings\":[\"json0\",\"bin1\"]"));
#else
  TEST_ASSERT_NOT_EQUAL(std::string::npos, r.payload.find("\"encodings\":[\"json0\"]"));
#endif
}

// §5 "New session": HELLO turns telemetry off.
void test_hello_turns_telemetry_off() {
  auto rig = makeRig();
  assertAck(rig->ask("SET_TELEMETRY", ",\"rate_hz\":100,\"fields\":[\"pos\"]"));
  rig->run(50);
  TEST_ASSERT_EQUAL(5, countType(rig->take(), "TELEMETRY"));
  TEST_ASSERT_EQUAL_STRING("HELLO_ACK", rig->ask("HELLO", kHello).t.c_str());
  TEST_ASSERT_EQUAL(0u, rig->device.telemetryRate());
  rig->run(100);
  TEST_ASSERT_EQUAL(0, countType(rig->take(), "TELEMETRY"));
}

// §5 "Version mismatch" and NACK UNSUPPORTED_VERSION, both ways (§6).
void test_unsupported_version() {
  auto rig = makeRig();
  rig->sendRaw("{\"v\":1,\"s\":42,\"t\":\"HELLO\",\"host\":\"x\",\"protocols\":[1]}");
  rig->poll();
  std::vector<Reply> rs = rig->take();
  TEST_ASSERT_EQUAL(1, rs.size());
  assertNack(rs[0], "UNSUPPORTED_VERSION");
  TEST_ASSERT_EQUAL(42, rs[0].re);

  const Reply r = rig->ask("HELLO", ",\"host\":\"x\",\"protocols\":[1,2]");
  assertNack(r, "UNSUPPORTED_VERSION");
  // A HELLO listing 0 among others is fine.
  TEST_ASSERT_EQUAL_STRING("HELLO_ACK",
                           rig->ask("HELLO", ",\"host\":\"x\",\"protocols\":[1,0]").t.c_str());
}

// ---- CAPABILITIES (§4, ADR-0009) ------------------------------------------------------

void test_capabilities_one_line() {
  auto rig = makeRig(1);
  const Reply r = rig->ask("GET_CAPABILITIES");
  TEST_ASSERT_EQUAL_STRING("CAPABILITIES", r.t.c_str());
  TEST_ASSERT_FALSE(r.more);
  TEST_ASSERT_EQUAL(1, r.cap_channels.size());
  TEST_ASSERT_EQUAL(250, r.watchdog_ms);
  TEST_ASSERT_EQUAL(500, r.max_telemetry_hz);
  TEST_ASSERT_EQUAL(1, r.features.size());
  TEST_ASSERT_EQUAL_STRING("set_zero", r.features[0].c_str());
  TEST_ASSERT_NOT_EQUAL(std::string::npos,
                        r.payload.find("\"motor\":[\"stepper_closed_loop\"],"
                                       "\"encoder\":[\"quadrature\",\"as5047_spi\"],"
                                       "\"control\":[\"position\",\"velocity\"],"
                                       "\"telemetry\":[\"pos\",\"vel\",\"cur\",\"err\",\"out\"],"
                                       "\"max_rate_hz\":1000"));
}

void test_capabilities_span_lines_with_four_channels() {
  auto rig = makeRig(4);
  const uint16_t s = rig->send("GET_CAPABILITIES");
  rig->poll();
  std::vector<Reply> rs = rig->take();
  TEST_ASSERT_TRUE(rs.size() >= 2);
  std::set<long> seqs;
  std::vector<long> chans;
  for (size_t i = 0; i < rs.size(); ++i) {
    const Reply& r = rs[i];
    TEST_ASSERT_EQUAL_STRING("CAPABILITIES", r.t.c_str());
    TEST_ASSERT_EQUAL(s, r.re);  // the same "re"
    seqs.insert(r.s);            // each its own "s"
    TEST_ASSERT_EQUAL(i + 1 < rs.size(), r.more);
    TEST_ASSERT_TRUE(r.payload.size() <= 512);
    TEST_ASSERT_EQUAL(250, r.watchdog_ms);
    TEST_ASSERT_EQUAL(500, r.max_telemetry_hz);
    TEST_ASSERT_EQUAL(1, r.features.size());
    chans.insert(chans.end(), r.cap_channels.begin(), r.cap_channels.end());
  }
  TEST_ASSERT_EQUAL(rs.size(), seqs.size());
  TEST_ASSERT_EQUAL(4, chans.size());
  for (long i = 0; i < 4; ++i) TEST_ASSERT_EQUAL(i, chans[static_cast<size_t>(i)]);
  std::printf("4 channels: CAPABILITIES in %u lines (%u, %u ... bytes)\n",
              static_cast<unsigned>(rs.size()), static_cast<unsigned>(rs[0].payload.size()),
              static_cast<unsigned>(rs[1].payload.size()));
}

// ---- STATUS -----------------------------------------------------------------------------

void test_status_states_and_channels() {
  auto rig = makeRig(2);
  rig->board.t_us += 1500000;
  Reply r = rig->ask("GET_STATUS");
  TEST_ASSERT_EQUAL_STRING("STATUS", r.t.c_str());
  TEST_ASSERT_EQUAL_STRING("idle", r.state.c_str());
  TEST_ASSERT_EQUAL(1500, r.uptime_ms);
  TEST_ASSERT_TRUE(r.has_vbus);
  TEST_ASSERT_EQUAL_DOUBLE(24.0, r.vbus);
  TEST_ASSERT_EQUAL(2, r.status.size());
  TEST_ASSERT_FALSE(r.status[0].enabled);
  TEST_ASSERT_EQUAL_STRING("", r.status[0].fault.c_str());
  TEST_ASSERT_NOT_EQUAL(std::string::npos, r.payload.find("{\"enabled\":false,\"homed\":false}"));

  assertAck(rig->ask("ENABLE", ",\"ch\":1"));
  assertAck(rig->ask("SET_ZERO", ",\"ch\":0,\"pos\":0.5"));
  r = rig->ask("GET_STATUS");
  TEST_ASSERT_EQUAL_STRING("enabled", r.state.c_str());
  TEST_ASSERT_FALSE(r.status[0].enabled);
  TEST_ASSERT_TRUE(r.status[0].homed);
  TEST_ASSERT_TRUE(r.status[1].enabled);
  TEST_ASSERT_FALSE(r.status[1].homed);

  TEST_ASSERT_TRUE(rig->inject(Fault::Overtemp, 0));
  r = rig->ask("GET_STATUS");
  TEST_ASSERT_EQUAL_STRING("fault", r.state.c_str());
  TEST_ASSERT_EQUAL_STRING("OVERTEMP", r.status[0].fault.c_str());
  TEST_ASSERT_EQUAL_STRING("", r.status[1].fault.c_str());

  rig->board.estop = true;
  rig->poll();
  r = rig->ask("GET_STATUS");
  TEST_ASSERT_EQUAL_STRING("estop", r.state.c_str());
}

// ---- CONFIGURE_JOINT ----------------------------------------------------------------

namespace {
struct RecordingSettings : IDriverSettings {
  int calls = 0;
  bool accept = true;
  int64_t microsteps = 0;
  bool configure(const char* motor, const char*) override {
    ++calls;
    protocol::settingInt(motor, "microsteps", &microsteps);
    return accept;
  }
};
}  // namespace

void test_configure_joint() {
  auto rig = makeRig(2);
  Channel& c = rig->axes[0].channel;
  assertAck(rig->ask("CONFIGURE_JOINT", configure(0, "stepper_closed_loop", "disable")));
  TEST_ASSERT_EQUAL_FLOAT(-1.5f, c.limits().min);
  TEST_ASSERT_EQUAL_FLOAT(1.5f, c.limits().max);
  TEST_ASSERT_EQUAL_FLOAT(3.0f, c.limits().vel);
  TEST_ASSERT_EQUAL_FLOAT(20.0f, c.limits().acc);
  TEST_ASSERT_EQUAL_FLOAT(40.0f, c.gains().kp);
  TEST_ASSERT_EQUAL(StopMode::Disable, c.stopMode());

  // CONFIG: an unsupported motor type, a channel that doesn't exist, an enabled channel.
  assertNack(rig->ask("CONFIGURE_JOINT", configure(0, "dc_brushed", "decel")), "CONFIG");
  assertNack(rig->ask("CONFIGURE_JOINT", configure(2, "stepper_closed_loop", "decel")), "CONFIG");
  assertAck(rig->ask("ENABLE", ",\"ch\":0"));
  assertNack(rig->ask("CONFIGURE_JOINT", configure(0, "stepper_closed_loop", "decel")), "CONFIG");
  TEST_ASSERT_EQUAL(StopMode::Disable, c.stopMode());  // unchanged
  assertAck(rig->ask("CONFIGURE_JOINT", configure(1, "stepper_closed_loop", "hold")));
}

void test_configure_joint_driver_settings() {
  RecordingSettings settings;
  std::unique_ptr<Rig> rig(new Rig(0, 250, false));
  ChannelInfo info = ChannelInfo::defaults();
  info.settings = &settings;
  TEST_ASSERT_TRUE(rig->device.addChannel(rig->axes[0].channel, info));
  rig->channels = 1;
  TEST_ASSERT_TRUE(rig->device.begin(rig->link, rig->board));
  assertAck(rig->ask("CONFIGURE_JOINT", configure(0, "stepper_closed_loop", "decel")));
  TEST_ASSERT_EQUAL(1, settings.calls);
  TEST_ASSERT_EQUAL(16, settings.microsteps);
  settings.accept = false;
  assertNack(rig->ask("CONFIGURE_JOINT", configure(0, "stepper_closed_loop", "decel")), "CONFIG");
}

// ---- ENABLE / DISABLE -----------------------------------------------------------------

void test_enable_disable_with_and_without_ch() {
  auto rig = makeRig(3);
  assertAck(rig->ask("ENABLE", ",\"ch\":1"));
  TEST_ASSERT_FALSE(rig->axes[0].channel.enabled());
  TEST_ASSERT_TRUE(rig->axes[1].channel.enabled());
  assertAck(rig->ask("ENABLE"));
  for (int i = 0; i < 3; ++i) TEST_ASSERT_TRUE(rig->axes[i].channel.enabled());
  assertAck(rig->ask("DISABLE", ",\"ch\":2"));
  TEST_ASSERT_FALSE(rig->axes[2].channel.enabled());
  TEST_ASSERT_TRUE(rig->axes[0].channel.enabled());
  assertAck(rig->ask("DISABLE"));
  for (int i = 0; i < 3; ++i) TEST_ASSERT_FALSE(rig->axes[i].channel.enabled());
  assertNack(rig->ask("ENABLE", ",\"ch\":3"), "CONFIG");
  assertNack(rig->ask("DISABLE", ",\"ch\":3"), "CONFIG");
}

// ---- SET_POSITION / SET_VELOCITY ------------------------------------------------------

void test_set_position_moves_and_is_checked() {
  auto rig = makeRig(2);
  assertNack(rig->ask("SET_POSITION", setPosition(0, 0.5)), "NOT_ENABLED");
  rig->enableAll();
  assertAck(rig->ask("SET_POSITION", setPosition(0, 0.5, ",\"vel_max\":2.0")));
  runWithHeartbeats(*rig, 1000);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.5f, rig->axes[0].channel.position());
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, rig->axes[1].channel.position());
  assertNack(rig->ask("SET_POSITION", setPosition(0, 7.0)), "LIMIT");
  assertNack(rig->ask("SET_POSITION", setPosition(5, 0.1)), "CONFIG");
}

void test_set_velocity() {
  auto rig = makeRig(1);
  assertNack(rig->ask("SET_VELOCITY", ",\"ch\":0,\"vel\":1.0"), "NOT_ENABLED");
  rig->enableAll();
  assertAck(rig->ask("SET_VELOCITY", ",\"ch\":0,\"vel\":1.0"));
  runWithHeartbeats(*rig, 500);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 1.0f, rig->axes[0].channel.velocity());
  assertNack(rig->ask("SET_VELOCITY", ",\"ch\":0,\"vel\":7.0"), "LIMIT");
  assertNack(rig->ask("SET_VELOCITY", ",\"ch\":1,\"vel\":1.0"), "CONFIG");
}

// DEVICE_PROTOCOL.md §6: a target or speed over the limit is refused, as
// FakeDevice refuses it. The wire value is compared in double, before it is
// narrowed to float: 6.0000001 rounds to the float 6.0f, but it is over 6.
void test_limits_are_compared_in_double_before_narrowing() {
  auto rig = makeRig(2);
  rig->enableAll();
  // The defaults: ±2π rad, 6 rad/s. 2π as Python writes it is accepted, the
  // next value up is refused (the float 2π, 6.2831855, is above both).
  assertNack(rig->ask("SET_VELOCITY", ",\"ch\":0,\"vel\":6.0000001"), "LIMIT");
  assertNack(rig->ask("SET_VELOCITY", ",\"ch\":0,\"vel\":-6.0000001"), "LIMIT");
  assertAck(rig->ask("SET_VELOCITY", ",\"ch\":0,\"vel\":6.0"));
  assertAck(rig->ask("SET_VELOCITY", ",\"ch\":0,\"vel\":-6.0"));
  assertNack(rig->ask("SET_POSITION", ",\"ch\":0,\"pos\":6.283185307179587"), "LIMIT");
  assertNack(rig->ask("SET_POSITION", ",\"ch\":0,\"pos\":-6.283185307179587"), "LIMIT");
  assertAck(rig->ask("SET_POSITION", ",\"ch\":0,\"pos\":6.283185307179586"));
  assertAck(rig->ask("SET_POSITION", ",\"ch\":0,\"pos\":-6.283185307179586"));

  // Configured limits that a float can't hold exactly (0.1 rounds up to
  // 0.100000001…): the limit as sent is the one that counts.
  assertAck(rig->ask("DISABLE", ",\"ch\":1"));
  assertAck(rig->ask("CONFIGURE_JOINT",
                     ",\"ch\":1,\"motor\":{\"type\":\"stepper_closed_loop\"},"
                     "\"encoder\":{\"type\":\"quadrature\",\"cpr\":4000},"
                     "\"limits\":{\"min\":-0.1,\"max\":0.1,\"vel\":0.3,\"acc\":20.0}"));
  assertAck(rig->ask("ENABLE", ",\"ch\":1"));
  assertNack(rig->ask("SET_POSITION", ",\"ch\":1,\"pos\":0.1000000001"), "LIMIT");
  assertNack(rig->ask("SET_POSITION", ",\"ch\":1,\"pos\":-0.1000000001"), "LIMIT");
  assertNack(rig->ask("SET_VELOCITY", ",\"ch\":1,\"vel\":0.3000000001"), "LIMIT");
  assertAck(rig->ask("SET_POSITION", ",\"ch\":1,\"pos\":0.1"));
  assertAck(rig->ask("SET_POSITION", ",\"ch\":1,\"pos\":-0.1"));
  assertAck(rig->ask("SET_VELOCITY", ",\"ch\":1,\"vel\":-0.3"));
  // "ack": false: refused the same way, without a reply; the target stays.
  TEST_ASSERT_EQUAL(0, rig->request("SET_POSITION",
                                    ",\"ch\":0,\"pos\":6.283185307179587,\"ack\":false")
                           .size());
  TEST_ASSERT_EQUAL_FLOAT(-6.2831855f, rig->axes[0].channel.target());
}

// §5 "Streaming setpoints" and "No reply": "ack": false gets neither ACK nor NACK.
void test_ack_false_gets_no_reply() {
  auto rig = makeRig(1);
  TEST_ASSERT_EQUAL(0, rig->request("SET_POSITION", setPosition(0, 0.2, ",\"ack\":false")).size());
  rig->enableAll();
  TEST_ASSERT_EQUAL(0, rig->request("SET_POSITION", setPosition(0, 0.2, ",\"ack\":false")).size());
  TEST_ASSERT_EQUAL(0, rig->request("SET_POSITION", setPosition(0, 9.0, ",\"ack\":false")).size());
  TEST_ASSERT_EQUAL(0, rig->request("SET_POSITION", setPosition(3, 0.1, ",\"ack\":false")).size());
  TEST_ASSERT_EQUAL(0, rig->request("SET_VELOCITY", ",\"ch\":0,\"vel\":9.0,\"ack\":false").size());
  TEST_ASSERT_EQUAL_FLOAT(0.2f, rig->axes[0].channel.target());
  // "ack": true is the same as leaving it out.
  assertAck(rig->ask("SET_POSITION", setPosition(0, 0.3, ",\"ack\":true")));
}

// ---- GET_FEEDBACK -----------------------------------------------------------------------

void test_get_feedback() {
  auto rig = makeRig(3);
  rig->enableAll();
  assertAck(rig->ask("SET_POSITION", setPosition(1, 0.25)));
  runWithHeartbeats(*rig, 500);
  std::vector<Reply> rs = rig->request("GET_FEEDBACK");
  TEST_ASSERT_EQUAL(3, rs.size());
  for (long i = 0; i < 3; ++i) {
    const Reply& r = rs[static_cast<size_t>(i)];
    TEST_ASSERT_EQUAL_STRING("FEEDBACK", r.t.c_str());
    TEST_ASSERT_EQUAL(i, r.ch);
    TEST_ASSERT_EQUAL(rig->next_s - 1, r.re);
    TEST_ASSERT_TRUE(r.has_cur);
    TEST_ASSERT_EQUAL((long long)rig->device.uptimeUs(), r.t_us);
  }
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 0.25, rs[1].pos);
  const Reply one = rig->ask("GET_FEEDBACK", ",\"ch\":1");
  TEST_ASSERT_EQUAL(1, one.ch);
  assertNack(rig->ask("GET_FEEDBACK", ",\"ch\":3"), "CONFIG");
}

// ---- SET_TELEMETRY ------------------------------------------------------------------------

void test_set_telemetry_config_and_field_order() {
  auto rig = makeRig(2);
  assertNack(rig->ask("SET_TELEMETRY", ",\"rate_hz\":501,\"fields\":[\"pos\"]"), "CONFIG");
  rig->enableAll();
  assertAck(rig->ask("SET_ZERO", ",\"ch\":1,\"pos\":0.75"));
  assertAck(rig->ask("SET_TELEMETRY", ",\"rate_hz\":500,\"fields\":[\"err\",\"pos\",\"cur\"]"));
  rig->run(2);
  std::vector<Reply> rs = rig->take();
  TEST_ASSERT_EQUAL(1, countType(rs, "TELEMETRY"));
  const Reply& t = rs.back();
  TEST_ASSERT_EQUAL_STRING("TELEMETRY", t.t.c_str());
  TEST_ASSERT_EQUAL(2, t.d.size());
  TEST_ASSERT_EQUAL(3, t.d[1].size());
  TEST_ASSERT_DOUBLE_WITHIN(1e-6, 0.0, t.d[1][0]);   // err
  TEST_ASSERT_DOUBLE_WITHIN(1e-6, 0.75, t.d[1][1]);  // pos
  TEST_ASSERT_TRUE(t.d[1][2] > 0.0);                 // cur: enabled, holding
  TEST_ASSERT_EQUAL((long long)rig->device.uptimeUs(), t.t_us);
  // rate 0 = off
  assertAck(rig->ask("SET_TELEMETRY", ",\"rate_hz\":0,\"fields\":[\"pos\"]"));
  rig->run(20);
  TEST_ASSERT_EQUAL(0, countType(rig->take(), "TELEMETRY"));
}

// Acceptance: 100 Hz for 2 s gives 200 ± 1 frames.
void test_telemetry_rate_100hz_for_2s() {
  auto rig = makeRig(2);
  assertAck(rig->ask("SET_TELEMETRY", ",\"rate_hz\":100,\"fields\":[\"pos\",\"vel\"]"));
  runWithHeartbeats(*rig, 2000);
  std::vector<Reply> rs = rig->take();
  const size_t frames = countType(rs, "TELEMETRY");
  std::printf("100 Hz for 2 s: %u TELEMETRY frames\n", static_cast<unsigned>(frames));
  TEST_ASSERT_UINT_WITHIN(1, 200, frames);
  long long last = -1;
  for (const Reply& r : rs) {
    if (r.t != "TELEMETRY") continue;
    if (last >= 0) TEST_ASSERT_EQUAL(10000, r.t_us - last);
    last = r.t_us;
  }
}

// ---- HEARTBEAT and the watchdog (§5) ----------------------------------------------------

void test_heartbeat_gets_no_reply_and_keeps_the_watchdog_quiet() {
  auto rig = makeRig(1);
  rig->enableAll();
  TEST_ASSERT_EQUAL(0, rig->request("HEARTBEAT").size());
  // The host sends one every watchdog_ms / 3 when there is no other traffic.
  runWithHeartbeats(*rig, 3000, 250 / 3);
  TEST_ASSERT_EQUAL(0, countType(rig->take(), "FAULT"));
  TEST_ASSERT_TRUE(rig->axes[0].channel.enabled());
  TEST_ASSERT_EQUAL(Fault::None, rig->axes[0].channel.fault());
}

// Acceptance: the watchdog fires at watchdog_ms ± 1 ms, FAULT WATCHDOG once, telemetry off.
void test_watchdog_fires_on_time_once_and_turns_telemetry_off() {
  auto rig = makeRig(2);
  TEST_ASSERT_EQUAL_STRING("HELLO_ACK", rig->ask("HELLO", kHello).t.c_str());
  assertAck(rig->ask("CONFIGURE_JOINT", configure(1, "stepper_closed_loop", "disable")));
  assertAck(rig->ask("SET_TELEMETRY", ",\"rate_hz\":100,\"fields\":[\"pos\"]"));
  assertAck(rig->ask("ENABLE"));  // the last message: t0
  const uint64_t t0 = rig->board.t_us;
  uint64_t fired = 0;
  size_t faults = 0;
  size_t telemetry_after = 0;
  for (int ms = 0; ms < 1000; ++ms) {
    rig->tick();
    for (const Reply& r : rig->take()) {
      if (r.t == "FAULT") {
        ++faults;
        TEST_ASSERT_EQUAL_STRING("WATCHDOG", r.code.c_str());
        TEST_ASSERT_EQUAL(-1, r.ch);  // the device's, not a channel's
        fired = rig->board.t_us;
      } else if (r.t == "TELEMETRY" && fired != 0) {
        ++telemetry_after;
      }
    }
  }
  const double after_ms = (fired - t0) / 1000.0;
  std::printf("watchdog_ms 250: FAULT WATCHDOG after %.3f ms, %u time(s)\n", after_ms,
              static_cast<unsigned>(faults));
  TEST_ASSERT_EQUAL(1, faults);
  TEST_ASSERT_DOUBLE_WITHIN(1.0, 250.0, after_ms);
  TEST_ASSERT_EQUAL(0, telemetry_after);
  TEST_ASSERT_EQUAL(0u, rig->device.telemetryRate());
  TEST_ASSERT_FALSE(rig->device.watchdogArmed());
  // Each enabled channel did its stop_mode and latched WATCHDOG.
  TEST_ASSERT_TRUE(rig->axes[0].channel.enabled());   // decel: holds, enabled
  TEST_ASSERT_FALSE(rig->axes[1].channel.enabled());  // disable
  TEST_ASSERT_EQUAL(Fault::Watchdog, rig->axes[0].channel.fault());
  TEST_ASSERT_EQUAL(Fault::Watchdog, rig->axes[1].channel.fault());
  TEST_ASSERT_EQUAL(1u, rig->device.stats().watchdog);

  // The next valid message re-arms it; motion needs CLEAR_FAULT + ENABLE (NACK WATCHDOG).
  assertNack(rig->ask("SET_POSITION", setPosition(0, 0.1)), "WATCHDOG");
  TEST_ASSERT_TRUE(rig->device.watchdogArmed());
  assertNack(rig->ask("ENABLE"), "WATCHDOG");
  assertAck(rig->ask("CLEAR_FAULT"));
  assertNack(rig->ask("SET_POSITION", setPosition(0, 0.1)), "NOT_ENABLED");
  assertAck(rig->ask("ENABLE"));
  assertAck(rig->ask("SET_POSITION", setPosition(0, 0.1)));
}

void test_watchdog_waits_for_the_first_valid_message() {
  auto rig = makeRig(1);
  rig->run(1000);
  TEST_ASSERT_FALSE(rig->device.watchdogArmed());
  // Dropped lines don't arm it either.
  rig->sendRaw("{\"v\":0,\"s\":1,\"t\":\"NOPE\"}");
  rig->link.in += "garbage\n";
  rig->run(1000);
  std::vector<Reply> rs = rig->take();
  TEST_ASSERT_EQUAL(1, rs.size());
  assertNack(rs[0], "UNKNOWN_TYPE");
  TEST_ASSERT_EQUAL(0, countType(rs, "FAULT"));
  rig->send("HEARTBEAT");
  rig->run(251);
  rs = rig->take();
  TEST_ASSERT_EQUAL(1, countType(rs, "FAULT"));
  // Nothing was enabled: nothing latched, but the FAULT is still reported.
  TEST_ASSERT_EQUAL(Fault::None, rig->axes[0].channel.fault());
}

// ---- STOP priority (§5) ---------------------------------------------------------------------

// Acceptance: a STOP queued behind 50 messages is processed first, and the
// queued motion is answered NACK STOPPED.
void test_stop_behind_50_messages_goes_first() {
  auto rig = makeRig(2);
  rig->enableAll();
  rig->take();
  std::vector<uint16_t> acked_motion;
  for (int i = 0; i < 48; ++i) {
    const bool streaming = i % 4 == 3;
    const uint16_t s = rig->send("SET_POSITION",
                                 setPosition(i % 2, 0.01 * i, streaming ? ",\"ack\":false" : ""));
    if (!streaming) acked_motion.push_back(s);
  }
  acked_motion.push_back(rig->send("SET_VELOCITY", ",\"ch\":1,\"vel\":1.0"));
  const uint16_t status = rig->send("GET_STATUS");  // not motion: still answered, after
  const uint16_t stop = rig->send("STOP", ",\"mode\":\"hold\"");
  rig->poll();
  std::vector<Reply> rs = rig->take();

  TEST_ASSERT_TRUE(rs.size() >= 2);
  assertAck(rs[0]);
  TEST_ASSERT_EQUAL(stop, rs[0].re);
  size_t i = 1;
  for (uint16_t s : acked_motion) {
    assertNack(rs[i], "STOPPED");
    TEST_ASSERT_EQUAL(s, rs[i].re);
    ++i;
  }
  TEST_ASSERT_EQUAL_STRING("STATUS", rs[i].t.c_str());
  TEST_ASSERT_EQUAL(status, rs[i].re);
  TEST_ASSERT_EQUAL(i + 1, rs.size());
  // Nothing moved.
  TEST_ASSERT_EQUAL_FLOAT(0.0f, rig->axes[0].channel.target());
  TEST_ASSERT_EQUAL_FLOAT(0.0f, rig->axes[1].channel.target());
  std::printf("STOP behind 50 messages: ACK first, then %u NACK STOPPED, then STATUS\n",
              static_cast<unsigned>(acked_motion.size()));
}

void test_stop_one_channel_discards_only_its_motion() {
  auto rig = makeRig(2);
  rig->enableAll();
  rig->take();
  const uint16_t to0 = rig->send("SET_POSITION", setPosition(0, 0.3));
  const uint16_t to1 = rig->send("SET_POSITION", setPosition(1, 0.3));
  const uint16_t enable_all = rig->send("ENABLE");  // no ch: it would restart channel 1 too
  const uint16_t enable0 = rig->send("ENABLE", ",\"ch\":0");
  const uint16_t stop = rig->send("STOP", ",\"ch\":1,\"mode\":\"disable\"");
  const uint16_t after = rig->send("SET_POSITION", setPosition(1, 0.3));  // after the STOP
  rig->poll();
  std::vector<Reply> rs = rig->take();
  TEST_ASSERT_EQUAL(6, rs.size());
  assertAck(rs[0]);
  TEST_ASSERT_EQUAL(stop, rs[0].re);
  assertNack(rs[1], "STOPPED");
  TEST_ASSERT_EQUAL(to1, rs[1].re);
  assertNack(rs[2], "STOPPED");
  TEST_ASSERT_EQUAL(enable_all, rs[2].re);
  assertAck(rs[3]);
  TEST_ASSERT_EQUAL(to0, rs[3].re);
  assertAck(rs[4]);
  TEST_ASSERT_EQUAL(enable0, rs[4].re);
  assertNack(rs[5], "NOT_ENABLED");  // channel 1 was disabled by the STOP
  TEST_ASSERT_EQUAL(after, rs[5].re);
  TEST_ASSERT_FALSE(rig->axes[1].channel.enabled());
  TEST_ASSERT_TRUE(rig->axes[0].channel.enabled());
}

void test_stop_modes() {
  auto rig = makeRig(1);
  rig->enableAll();
  assertAck(rig->ask("SET_VELOCITY", ",\"ch\":0,\"vel\":3.0"));
  runWithHeartbeats(*rig, 300);
  assertAck(rig->ask("STOP"));  // mode "decel" when omitted
  runWithHeartbeats(*rig, 300);
  TEST_ASSERT_TRUE(rig->axes[0].channel.enabled());
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.0f, rig->axes[0].channel.setpointVelocity());
  assertAck(rig->ask("STOP", ",\"mode\":\"disable\""));
  TEST_ASSERT_FALSE(rig->axes[0].channel.enabled());
  assertNack(rig->ask("STOP", ",\"ch\":4"), "CONFIG");
}

// ---- Faults (§6) ----------------------------------------------------------------------------

// Acceptance: a fault latches until CLEAR_FAULT + ENABLE. A stalled motor
// raises FOLLOWING_ERROR, reported once with its channel.
void test_fault_latches_until_clear_fault_and_enable() {
  auto rig = makeRig(2);
  rig->enableAll();
  rig->axes[1].motor.setBlocked(true);
  assertAck(rig->ask("SET_POSITION", setPosition(1, 1.5)));
  std::vector<Reply> faults;
  for (int ms = 0; ms < 1000; ++ms) {
    if (ms % 50 == 0) rig->send("HEARTBEAT");
    rig->tick();
    for (const Reply& r : rig->take()) {
      if (r.t == "FAULT") faults.push_back(r);
    }
  }
  TEST_ASSERT_EQUAL(1, faults.size());
  TEST_ASSERT_EQUAL_STRING("FOLLOWING_ERROR", faults[0].code.c_str());
  TEST_ASSERT_EQUAL(1, faults[0].ch);
  TEST_ASSERT_FALSE(rig->axes[1].channel.enabled());
  TEST_ASSERT_TRUE(rig->axes[0].channel.enabled());

  rig->axes[1].motor.setBlocked(false);
  assertNack(rig->ask("SET_POSITION", setPosition(1, 0.1)), "FOLLOWING_ERROR");
  assertNack(rig->ask("ENABLE", ",\"ch\":1"), "FOLLOWING_ERROR");
  assertNack(rig->ask("ENABLE"), "FOLLOWING_ERROR");  // all or nothing
  assertAck(rig->ask("CLEAR_FAULT", ",\"ch\":1"));
  assertNack(rig->ask("SET_POSITION", setPosition(1, 0.1)), "NOT_ENABLED");
  assertAck(rig->ask("ENABLE", ",\"ch\":1"));
  assertAck(rig->ask("SET_POSITION", setPosition(1, 0.1)));
  assertNack(rig->ask("CLEAR_FAULT", ",\"ch\":2"), "CONFIG");
}

// Every fault code of §6 refuses motion with its own code while latched.
void test_motion_is_refused_with_the_latched_fault_code() {
  const Fault codes[] = {Fault::Limit,       Fault::FollowingError, Fault::Encoder,
                         Fault::Overcurrent, Fault::Overtemp,       Fault::Undervoltage};
  auto rig = makeRig(1);
  rig->enableAll();
  for (Fault code : codes) {
    rig->take();
    TEST_ASSERT_TRUE(rig->inject(code, 0));
    std::vector<Reply> rs = rig->take();
    TEST_ASSERT_EQUAL(1, rs.size());
    TEST_ASSERT_EQUAL_STRING("FAULT", rs[0].t.c_str());
    TEST_ASSERT_EQUAL_STRING(faultCode(code), rs[0].code.c_str());
    TEST_ASSERT_EQUAL(0, rs[0].ch);
    // LIMIT does a decel stop (still enabled); the others disable.
    TEST_ASSERT_EQUAL(code == Fault::Limit, rig->axes[0].channel.enabled());
    assertNack(rig->ask("SET_POSITION", setPosition(0, 0.1)), faultCode(code));
    assertNack(rig->ask("SET_VELOCITY", ",\"ch\":0,\"vel\":0.1"), faultCode(code));
    assertAck(rig->ask("CLEAR_FAULT"));
    assertAck(rig->ask("ENABLE"));
    rig->run(5);
  }
  // "all" raises it on every channel and sends one FAULT without "ch".
  TEST_ASSERT_TRUE(rig->inject(Fault::Overcurrent, -1));
  std::vector<Reply> rs = rig->take();
  TEST_ASSERT_EQUAL(1, rs.size());
  TEST_ASSERT_EQUAL(-1, rs[0].ch);
  TEST_ASSERT_FALSE(rig->inject(Fault::Estop, 0));
  Fault parsed = Fault::None;
  TEST_ASSERT_TRUE(faultFromCode("UNDERVOLTAGE", &parsed));
  TEST_ASSERT_EQUAL(Fault::Undervoltage, parsed);
  TEST_ASSERT_FALSE(faultFromCode("NOT_ENABLED", &parsed));
  TEST_ASSERT_FALSE(faultFromCode(nullptr, &parsed));
  TEST_ASSERT_FALSE(rig->inject(Fault::Limit, 1));
}

void test_encoder_fault_is_reported_even_when_disabled() {
  auto rig = makeRig(2);
  rig->axes[1].encoder.setHealthy(false);
  rig->run(3);
  std::vector<Reply> rs = rig->take();
  TEST_ASSERT_EQUAL(1, rs.size());
  TEST_ASSERT_EQUAL_STRING("FAULT", rs[0].t.c_str());
  TEST_ASSERT_EQUAL_STRING("ENCODER", rs[0].code.c_str());
  TEST_ASSERT_EQUAL(1, rs[0].ch);
  assertNack(rig->ask("ENABLE", ",\"ch\":1"), "ENCODER");
}

// ESTOP: disables all, latched until the input is released and CLEAR_FAULT arrives.
void test_estop() {
  auto rig = makeRig(2);
  rig->enableAll();
  assertAck(rig->ask("SET_VELOCITY", ",\"ch\":0,\"vel\":1.0"));
  rig->board.estop = true;
  runWithHeartbeats(*rig, 100);
  std::vector<Reply> rs = rig->take();
  TEST_ASSERT_EQUAL(1, countType(rs, "FAULT"));
  TEST_ASSERT_EQUAL_STRING("ESTOP", rs[0].code.c_str());
  TEST_ASSERT_EQUAL(-1, rs[0].ch);
  TEST_ASSERT_FALSE(rig->axes[0].channel.enabled());
  TEST_ASSERT_FALSE(rig->axes[1].channel.enabled());
  TEST_ASSERT_EQUAL_STRING("estop", rig->ask("GET_STATUS").state.c_str());
  assertNack(rig->ask("ENABLE"), "ESTOP");
  assertNack(rig->ask("CLEAR_FAULT"), "ESTOP");
  assertNack(rig->ask("SET_POSITION", setPosition(0, 0.1)), "ESTOP");

  rig->board.estop = false;
  rig->poll();
  TEST_ASSERT_EQUAL_STRING("fault", rig->ask("GET_STATUS").state.c_str());
  assertNack(rig->ask("ENABLE"), "ESTOP");  // released, not cleared
  assertAck(rig->ask("CLEAR_FAULT"));
  TEST_ASSERT_EQUAL_STRING("idle", rig->ask("GET_STATUS").state.c_str());
  assertAck(rig->ask("ENABLE"));
  assertAck(rig->ask("SET_POSITION", setPosition(0, 0.1)));
}

// ---- SET_ZERO -----------------------------------------------------------------------------

void test_set_zero() {
  auto rig = makeRig(2);
  rig->axes[0].motor.setPosition(0.4f);
  rig->run(2);
  assertAck(rig->ask("SET_ZERO", ",\"ch\":0,\"pos\":1.0"));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, rig->axes[0].channel.position());
  TEST_ASSERT_TRUE(rig->axes[0].channel.homed());
  rig->run(2);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, rig->axes[0].channel.position());
  assertNack(rig->ask("SET_ZERO", ",\"ch\":2,\"pos\":0.0"), "CONFIG");
}

// ---- Bad lines (§2, §5 "No reply", §6) ----------------------------------------------------

void test_unknown_type_and_invalid() {
  auto rig = makeRig(1);
  rig->sendRaw("{\"v\":0,\"s\":7,\"t\":\"FLY\"}");
  rig->sendRaw("{\"v\":0,\"s\":8,\"t\":\"SET_POSITION\",\"ch\":0}");               // no pos
  rig->sendRaw("{\"v\":0,\"s\":9,\"t\":\"SET_POSITION\",\"ch\":0,\"pos\":\"1\"}");  // a string
  rig->sendRaw("{\"v\":0,\"s\":10,\"t\":\"ENABLE\",\"extra\":1}");                // unknown field
  rig->poll();
  std::vector<Reply> rs = rig->take();
  TEST_ASSERT_EQUAL(4, rs.size());
  assertNack(rs[0], "UNKNOWN_TYPE");
  TEST_ASSERT_EQUAL(7, rs[0].re);
  for (size_t i = 1; i < 4; ++i) {
    assertNack(rs[i], "INVALID");
    TEST_ASSERT_EQUAL(static_cast<long>(7 + i), rs[i].re);
  }
}

void test_no_reply_without_a_readable_s_or_with_bad_framing() {
  auto rig = makeRig(1);
  rig->sendRaw("{\"v\":0,\"s\":\"x\",\"t\":\"FLY\"}");     // s unreadable
  rig->sendRaw("{\"v\":0,\"t\":\"GET_STATUS\"}");          // s missing
  rig->sendRaw("{\"v\":1,\"s\":-1,\"t\":\"GET_STATUS\"}");  // wrong v and s
  rig->link.in += "{\"v\":0,\"s\":3,\"t\":\"GET_STATUS\"}*0000\n";  // bad CRC
  rig->link.in += "{\"v\":0,\"s\":4,\"t\":\"GET_STATUS\"}\n";       // no CRC
  rig->link.in += std::string(600, 'x') + "\n";                    // too long
  rig->poll();
  TEST_ASSERT_EQUAL(0, rig->take().size());
  const protocol::DecoderStats& st = rig->device.decoderStats();
  TEST_ASSERT_EQUAL(1u, st.droppedFor(protocol::DropReason::Crc));
  TEST_ASSERT_EQUAL(1u, st.droppedFor(protocol::DropReason::Framing));
  TEST_ASSERT_EQUAL(1u, st.droppedFor(protocol::DropReason::TooLong));
  // The link still works.
  TEST_ASSERT_EQUAL_STRING("STATUS", rig->ask("GET_STATUS").t.c_str());
}

// ---- §5: ACK timeout, retries, line size ------------------------------------------------

// §5 "ACK timeout": every request is answered in the poll() that reads it,
// so a 100 ms timeout over serial holds whatever the poll rate above 10 Hz.
// Lines split across reads, and input that arrives in small chunks, decode the same.
void test_every_request_is_answered_in_the_same_poll() {
  auto rig = makeRig(2);
  const char* types[] = {"GET_CAPABILITIES", "GET_STATUS", "ENABLE",  "DISABLE",
                         "GET_FEEDBACK",     "CLEAR_FAULT"};
  for (const char* t : types) TEST_ASSERT_TRUE(rig->request(t).size() >= 1);
  rig->link.chunk = 7;
  rig->send("GET_STATUS");
  rig->send("ENABLE", ",\"ch\":0");
  rig->poll();
  TEST_ASSERT_EQUAL(2, rig->take().size());
  // Half a line now, the rest later.
  rig->link.chunk = 0;
  const std::string before = rig->link.in;
  rig->send("GET_STATUS");
  const std::string line = rig->link.in.substr(before.size());
  rig->link.in.resize(before.size() + 10);
  rig->poll();
  TEST_ASSERT_EQUAL(0, rig->take().size());
  rig->link.in += line.substr(10);
  rig->poll();
  TEST_ASSERT_EQUAL(1, rig->take().size());
}

// §5 "Retries": idempotent messages may arrive twice with the same "s"; each is answered.
void test_a_retried_request_is_answered_again() {
  auto rig = makeRig(1);
  const std::string line = "{\"v\":0,\"s\":77,\"t\":\"CONFIGURE_JOINT\"" +
                           configure(0, "stepper_closed_loop", "decel") + "}";
  rig->sendRaw(line);
  rig->sendRaw(line);
  rig->poll();
  std::vector<Reply> rs = rig->take();
  TEST_ASSERT_EQUAL(2, rs.size());
  for (const Reply& r : rs) {
    assertAck(r);
    TEST_ASSERT_EQUAL(77, r.re);
  }
  TEST_ASSERT_TRUE(rs[0].s != rs[1].s);
}

// §5 "Line size": STATUS and TELEMETRY fit one line with 7 channels, an 8th is refused.
void test_seven_channels_fit_one_line() {
  std::unique_ptr<Rig> rig(new Rig(7, 250, false));
  TEST_ASSERT_FALSE(rig->device.addChannel(rig->axes[7].channel));
  TEST_ASSERT_TRUE(rig->device.begin(rig->link, rig->board));
  rig->enableAll();
  for (int i = 0; i < 7; ++i) TEST_ASSERT_TRUE(rig->inject(Fault::FollowingError, i));
  for (int i = 0; i < 7; ++i) {
    assertAck(rig->ask("SET_ZERO", ",\"ch\":" + std::to_string(i) + ",\"pos\":-123.456789"));
  }
  const Reply st = rig->ask("GET_STATUS");
  TEST_ASSERT_EQUAL(7, st.status.size());
  assertAck(
      rig->ask("SET_TELEMETRY", ",\"rate_hz\":100,\"fields\":[\"pos\",\"vel\",\"cur\",\"err\",\"out\"]"));
  rig->run(10);
  std::vector<Reply> rs = rig->take();
  TEST_ASSERT_EQUAL(1, countType(rs, "TELEMETRY"));
  TEST_ASSERT_EQUAL(7, rs.back().d.size());
  std::printf("7 channels: STATUS %u B, TELEMETRY %u B (limit 512)\n",
              static_cast<unsigned>(st.payload.size()),
              static_cast<unsigned>(rs.back().payload.size()));
  TEST_ASSERT_EQUAL(0u, rig->device.stats().too_long);
}

// ---- Robustness and the threading contract ------------------------------------------------

void test_a_full_queue_is_handled_in_order() {
  auto rig = makeRig(1);
  rig->enableAll();
  rig->take();
  const size_t n = RoboSimDevice::kQueueDepth + 36;
  std::vector<uint16_t> sent;
  for (size_t i = 0; i < n; ++i) sent.push_back(rig->send("SET_POSITION", setPosition(0, 0.001 * i)));
  rig->poll();
  std::vector<Reply> rs = rig->take();
  TEST_ASSERT_EQUAL(n, rs.size());
  for (size_t i = 0; i < n; ++i) {
    assertAck(rs[i]);
    TEST_ASSERT_EQUAL(sent[i], rs[i].re);
  }
  TEST_ASSERT_EQUAL(36u, rig->device.stats().queue_full);
}

void test_lock_is_taken_by_control_tick_and_never_across_writes() {
  auto rig = makeRig(2);
  const uint32_t before = rig->board.locks;
  rig->device.controlTick(0.001f);
  TEST_ASSERT_EQUAL(before + 1, rig->board.locks);
  rig->enableAll();
  assertAck(rig->ask("SET_TELEMETRY", ",\"rate_hz\":200,\"fields\":[\"pos\"]"));
  rig->send("STOP");
  rig->board.estop = true;
  runWithHeartbeats(*rig, 300);
  // Rig::collect() checked after every poll: no nesting, no write under the lock.
  TEST_ASSERT_EQUAL(1, rig->board.max_depth);
  TEST_ASSERT_EQUAL(0, rig->link.writes_under_lock);
}

void test_set_up_rules() {
  std::unique_ptr<Rig> rig(new Rig(0, 250, false));
  TEST_ASSERT_FALSE(rig->device.begin(rig->link, rig->board));  // no channel
  TEST_ASSERT_TRUE(rig->device.addChannel(rig->axes[0].channel));
  rig->device.setMaxTelemetryHz(1000);
  static const char* const kFeatures[] = {"set_zero", "pid_tuning"};
  rig->device.setFeatures({kFeatures, 2});
  TEST_ASSERT_TRUE(rig->device.begin(rig->link, rig->board));
  TEST_ASSERT_FALSE(rig->device.begin(rig->link, rig->board));
  TEST_ASSERT_FALSE(rig->device.addChannel(rig->axes[1].channel));
  rig->channels = 1;
  const Reply caps = rig->ask("GET_CAPABILITIES");
  TEST_ASSERT_EQUAL(1000, caps.max_telemetry_hz);
  TEST_ASSERT_EQUAL(2, caps.features.size());
  // Motors start disabled (SAFETY.md rule 1).
  TEST_ASSERT_FALSE(rig->axes[0].channel.enabled());
  TEST_ASSERT_FALSE(rig->axes[0].motor.enabled());
}

// ---- SET_GAINS (ADR-0011), DRIVER, and IChannel (P5-T9) ---------------------------------

namespace {

std::unique_ptr<Rig> makeGainsRig(size_t channels = 2) {
  return std::unique_ptr<Rig>(new Rig(channels, 250, true, ChannelInfo::pidDefaults()));
}

std::string gains(int ch, const char* entries) {
  return ",\"ch\":" + std::to_string(ch) + ",\"gains\":{" + entries + "}";
}

/// CONFIGURE_JOINT like configure(), but without "pid".
std::string configureWithoutPid(int ch) {
  return ",\"ch\":" + std::to_string(ch) +
         ",\"motor\":{\"type\":\"stepper_closed_loop\"},\"encoder\":{\"type\":\"quadrature\"},"
         "\"limits\":{\"min\":-1.5,\"max\":1.5,\"vel\":3.0,\"acc\":20.0}";
}

}  // namespace

void test_capabilities_list_gains_and_pid_tuning() {
  auto rig = makeGainsRig(1);
  const Reply r = rig->ask("GET_CAPABILITIES");
  TEST_ASSERT_EQUAL(2, r.features.size());
  TEST_ASSERT_EQUAL_STRING("set_zero", r.features[0].c_str());
  TEST_ASSERT_EQUAL_STRING("pid_tuning", r.features[1].c_str());
  // §4: "gains" right after "max_rate_hz".
  TEST_ASSERT_NOT_EQUAL(std::string::npos,
                        r.payload.find("\"max_rate_hz\":1000,\"gains\":[\"kp\",\"ki\",\"kd\",\"i_max\"]}"));
  TEST_ASSERT_EQUAL(1, r.cap_gains.size());
  TEST_ASSERT_EQUAL(4, r.cap_gains[0].size());

  // One tunable channel is enough for pid_tuning; the other lists no gains.
  // A features list that has pid_tuning already doesn't get it twice.
  std::unique_ptr<Rig> mixed(new Rig(0, 250, false));
  TEST_ASSERT_TRUE(mixed->device.addChannel(mixed->axes[0].channel));
  TEST_ASSERT_TRUE(mixed->device.addChannel(mixed->axes[1].channel, ChannelInfo::pidDefaults()));
  static const char* const kFeatures[] = {"pid_tuning", "set_zero"};
  mixed->device.setFeatures({kFeatures, 2});
  TEST_ASSERT_TRUE(mixed->device.begin(mixed->link, mixed->board));
  mixed->channels = 2;
  TEST_ASSERT_TRUE(mixed->device.pidTuning());
  std::vector<Reply> lines = mixed->request("GET_CAPABILITIES");  // 2 lines (ADR-0009)
  std::vector<std::vector<std::string>> per_channel;
  for (const Reply& m : lines) {
    TEST_ASSERT_EQUAL(2, m.features.size());
    TEST_ASSERT_EQUAL(std::string::npos, m.payload.find("\"gains\":[]"));  // left out, not empty
    per_channel.insert(per_channel.end(), m.cap_gains.begin(), m.cap_gains.end());
  }
  TEST_ASSERT_EQUAL(2, per_channel.size());
  TEST_ASSERT_EQUAL(0, per_channel[0].size());
  TEST_ASSERT_EQUAL(4, per_channel[1].size());
}

// ADR-0009 with gains: 7 tunable channels still split into lines of <= 512 bytes.
void test_capabilities_with_gains_span_lines_for_seven_channels() {
  std::unique_ptr<Rig> rig(new Rig(7, 250, true, ChannelInfo::pidDefaults()));
  const uint16_t s = rig->send("GET_CAPABILITIES");
  rig->poll();
  std::vector<Reply> rs = rig->take();
  std::vector<long> chans;
  for (size_t i = 0; i < rs.size(); ++i) {
    const Reply& r = rs[i];
    TEST_ASSERT_EQUAL_STRING("CAPABILITIES", r.t.c_str());
    TEST_ASSERT_EQUAL(s, r.re);
    TEST_ASSERT_EQUAL(i + 1 < rs.size(), r.more);
    TEST_ASSERT_TRUE(r.payload.size() <= 512);
    TEST_ASSERT_EQUAL(2, r.features.size());  // pid_tuning on every line
    for (size_t k = 0; k < r.cap_gains.size(); ++k) TEST_ASSERT_EQUAL(4, r.cap_gains[k].size());
    chans.insert(chans.end(), r.cap_channels.begin(), r.cap_channels.end());
  }
  TEST_ASSERT_EQUAL(7, chans.size());
  for (long i = 0; i < 7; ++i) TEST_ASSERT_EQUAL(i, chans[static_cast<size_t>(i)]);
  TEST_ASSERT_EQUAL(0u, rig->device.stats().too_long);
  std::printf("7 channels with gains: CAPABILITIES in %u lines (first %u B)\n",
              static_cast<unsigned>(rs.size()), static_cast<unsigned>(rs[0].payload.size()));
}

// gains_checks.py's accepted_while_enabled, natively: ACK, nothing jumps or faults.
void test_set_gains_while_enabled() {
  auto rig = makeGainsRig(1);
  rig->enableAll();
  assertAck(rig->ask("SET_POSITION", setPosition(0, 1.5)));
  runWithHeartbeats(*rig, 250);  // mid-move (about 0.45 s in all)
  assertAck(rig->ask("SET_TELEMETRY", ",\"rate_hz\":200,\"fields\":[\"pos\",\"err\"]"));
  runWithHeartbeats(*rig, 50);
  const float target = rig->axes[0].channel.target();
  rig->take();
  assertAck(rig->ask("SET_GAINS", gains(0, "\"kp\":25.0,\"kd\":0.01")));
  TEST_ASSERT_EQUAL_FLOAT(25.0f, rig->axes[0].channel.gains().kp);
  TEST_ASSERT_EQUAL_FLOAT(0.01f, rig->axes[0].pid.gains().kd);
  TEST_ASSERT_EQUAL_FLOAT(target, rig->axes[0].channel.target());
  runWithHeartbeats(*rig, 500);
  std::vector<Reply> rs = rig->take();
  TEST_ASSERT_EQUAL(0, countType(rs, "FAULT"));
  std::vector<double> errors;
  for (const Reply& r : rs) {
    if (r.t == "TELEMETRY") errors.push_back(r.d[0][1]);
  }
  TEST_ASSERT_TRUE(errors.size() >= 10);
  for (size_t i = 1; i < errors.size(); ++i) {
    TEST_ASSERT_TRUE(std::fabs(errors[i] - errors[i - 1]) < 0.02);  // gains_checks' bound
  }
  const Reply st = rig->ask("GET_STATUS");
  TEST_ASSERT_TRUE(st.status[0].enabled);
  TEST_ASSERT_EQUAL_STRING("", st.status[0].fault.c_str());
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 1.5f, rig->axes[0].channel.position());
}

void test_set_gains_rules() {
  auto rig = makeGainsRig(2);
  TEST_ASSERT_EQUAL_STRING("HELLO_ACK", rig->ask("HELLO", kHello).t.c_str());
  Channel& c = rig->axes[0].channel;

  // Disabled: accepted too; names not sent keep their value.
  const float kp = c.gains().kp;
  assertAck(rig->ask("SET_GAINS", gains(0, "\"i_max\":0.5")));
  TEST_ASSERT_EQUAL_FLOAT(0.5f, c.gains().i_max);
  TEST_ASSERT_EQUAL_FLOAT(kp, c.gains().kp);
  TEST_ASSERT_FALSE(c.enabled());

  // A name spelled with an escape is the same name (keys are compared unescaped).
  assertAck(rig->ask("SET_GAINS", gains(0, "\"\\u006bp\":12")));
  TEST_ASSERT_EQUAL_FLOAT(12.0f, c.gains().kp);

  // Unknown names: INVALID, and nothing changes (all or nothing).
  Reply r = rig->ask("SET_GAINS", gains(0, "\"kp\":3,\"kq\":1"));
  assertNack(r, "INVALID");
  TEST_ASSERT_NOT_EQUAL(std::string::npos, r.msg.find("kp, ki, kd, i_max"));
  TEST_ASSERT_EQUAL_FLOAT(12.0f, c.gains().kp);
  assertNack(rig->ask("SET_GAINS", gains(0, "\"KP\":1")), "INVALID");
  assertNack(rig->ask("SET_GAINS", gains(0, "\"kp\\u0000\":1")), "INVALID");
  assertNack(rig->ask("SET_GAINS", gains(0, "\"kpxxxxxxxxxxxxxxxxxxxxxxxxxxxx\":1")), "INVALID");
  // More entries than the device keeps: some of them can't be its names.
  assertNack(rig->ask("SET_GAINS", gains(0, "\"kp\":1,\"ki\":1,\"kd\":1,\"i_max\":1,\"a\":1,"
                                             "\"b\":1,\"c\":1,\"d\":1,\"e\":1")),
             "INVALID");
  TEST_ASSERT_EQUAL_FLOAT(12.0f, c.gains().kp);

  // Values: negative, empty, not a number (the decoder: INVALID); too big for a float.
  assertNack(rig->ask("SET_GAINS", gains(0, "\"kp\":-1.0")), "INVALID");
  assertNack(rig->ask("SET_GAINS", gains(0, "")), "INVALID");
  assertNack(rig->ask("SET_GAINS", gains(0, "\"kp\":\"1\"")), "INVALID");
  assertNack(rig->ask("SET_GAINS", gains(0, "\"kp\":1e300")), "INVALID");
  TEST_ASSERT_EQUAL_FLOAT(12.0f, c.gains().kp);

  // No such channel: CONFIG.
  assertNack(rig->ask("SET_GAINS", gains(2, "\"kp\":1")), "CONFIG");

  // Idempotent (§5): a retry with the same "s" is answered again, the same way.
  const std::string line = "{\"v\":0,\"s\":900,\"t\":\"SET_GAINS\",\"ch\":1,\"gains\":{\"ki\":2}}";
  rig->sendRaw(line);
  rig->sendRaw(line);
  rig->poll();
  std::vector<Reply> rs = rig->take();
  TEST_ASSERT_EQUAL(2, rs.size());
  for (const Reply& x : rs) {
    assertAck(x);
    TEST_ASSERT_EQUAL(900, x.re);
  }
  TEST_ASSERT_EQUAL_FLOAT(2.0f, rig->axes[1].channel.gains().ki);

  // CONFIGURE_JOINT without "pid" keeps the gains SET_GAINS set (§3); with
  // "pid" it sets every gain it names.
  assertAck(rig->ask("SET_GAINS", gains(0, "\"kp\":7")));
  assertAck(rig->ask("CONFIGURE_JOINT", configureWithoutPid(0)));
  TEST_ASSERT_EQUAL_FLOAT(7.0f, c.gains().kp);
  TEST_ASSERT_EQUAL_FLOAT(0.5f, c.gains().i_max);
  assertAck(rig->ask("CONFIGURE_JOINT", configure(0, "stepper_closed_loop", "decel")));
  TEST_ASSERT_EQUAL_FLOAT(40.0f, c.gains().kp);

  // A latched fault stays latched: SET_GAINS is answered and changes nothing else.
  TEST_ASSERT_TRUE(rig->inject(Fault::FollowingError, 0));
  rig->take();
  assertAck(rig->ask("SET_GAINS", gains(0, "\"kd\":0.2")));
  const Reply st = rig->ask("GET_STATUS");
  TEST_ASSERT_EQUAL_STRING("FOLLOWING_ERROR", st.status[0].fault.c_str());
  TEST_ASSERT_EQUAL_STRING("fault", st.state.c_str());

  // STOP doesn't discard a queued SET_GAINS: it isn't motion.
  const uint16_t queued = rig->send("SET_GAINS", gains(1, "\"kd\":0.3"));
  rig->send("STOP");
  rig->poll();
  rs = rig->take();
  TEST_ASSERT_EQUAL(2, rs.size());
  for (const Reply& x : rs) {
    if (x.re == queued) assertAck(x);
  }
  TEST_ASSERT_EQUAL_FLOAT(0.3f, rig->axes[1].channel.gains().kd);
}

void test_set_gains_needs_pid_tuning_and_gains() {
  // No channel lists gains: SET_GAINS is a type this device doesn't know.
  auto plain = makeRig(1);
  TEST_ASSERT_FALSE(plain->device.pidTuning());
  Reply r = plain->ask("SET_GAINS", gains(0, "\"kp\":1"));
  assertNack(r, "UNKNOWN_TYPE");
  TEST_ASSERT_EQUAL(plain->next_s - 1, r.re);
  // ... before the channel is checked (FakeDevice's order).
  assertNack(plain->ask("SET_GAINS", gains(9, "\"kp\":1")), "UNKNOWN_TYPE");
  // A bad line is INVALID whatever the device supports (the decoder answers).
  assertNack(plain->ask("SET_GAINS", gains(0, "\"kp\":-1")), "INVALID");

  // pid_tuning, but this channel has no gains: INVALID.
  std::unique_ptr<Rig> mixed(new Rig(0, 250, false));
  TEST_ASSERT_TRUE(mixed->device.addChannel(mixed->axes[0].channel, ChannelInfo::pidDefaults()));
  TEST_ASSERT_TRUE(mixed->device.addChannel(mixed->axes[1].channel));
  TEST_ASSERT_TRUE(mixed->device.begin(mixed->link, mixed->board));
  mixed->channels = 2;
  r = mixed->ask("SET_GAINS", gains(1, "\"kp\":1"));
  assertNack(r, "INVALID");
  TEST_ASSERT_NOT_EQUAL(std::string::npos, r.msg.find("no gains"));
  assertAck(mixed->ask("SET_GAINS", gains(0, "\"kp\":1")));
}

void test_set_up_rejects_bad_gain_lists() {
  std::unique_ptr<Rig> rig(new Rig(0, 250, false));
  static const char* const kNine[] = {"a", "b", "c", "d", "e", "f", "g", "h", "i"};
  static const char* const kEmptyName[] = {"kp", ""};
  static const char* const kLongName[] = {"abcdefghijklmnopqrstuvwx"};  // 24 bytes
  static const char* const kRepeat[] = {"kp", "ki", "kp"};
  static const char* const kOdrive[] = {"pos_gain", "vel_gain", "vel_integrator_gain"};
  ChannelInfo info = ChannelInfo::defaults();
  info.gains = {kNine, 9};
  TEST_ASSERT_FALSE(rig->device.addChannel(rig->axes[0].channel, info));
  info.gains = {kEmptyName, 2};
  TEST_ASSERT_FALSE(rig->device.addChannel(rig->axes[0].channel, info));
  info.gains = {kLongName, 1};
  TEST_ASSERT_FALSE(rig->device.addChannel(rig->axes[0].channel, info));
  info.gains = {kRepeat, 3};
  TEST_ASSERT_FALSE(rig->device.addChannel(rig->axes[0].channel, info));
  info.gains = {nullptr, 2};
  TEST_ASSERT_FALSE(rig->device.addChannel(rig->axes[0].channel, info));
  TEST_ASSERT_EQUAL(0, rig->device.channelCount());
  info.gains = {kNine, 8};  // 8 is the most
  TEST_ASSERT_TRUE(rig->device.addChannel(rig->axes[0].channel, info));
  info.gains = {kOdrive, 3};
  TEST_ASSERT_TRUE(rig->device.addChannel(rig->axes[1].channel, info));
}

void test_driver_fault() {
  Fault f = Fault::None;
  TEST_ASSERT_TRUE(faultFromCode("DRIVER", &f));
  TEST_ASSERT_EQUAL(Fault::Driver, f);
  auto rig = makeRig(2);
  rig->enableAll();
  rig->take();
  TEST_ASSERT_TRUE(rig->inject(Fault::Driver, 1));
  std::vector<Reply> rs = rig->take();
  TEST_ASSERT_EQUAL(1, rs.size());
  TEST_ASSERT_EQUAL_STRING("FAULT", rs[0].t.c_str());
  TEST_ASSERT_EQUAL_STRING("DRIVER", rs[0].code.c_str());
  TEST_ASSERT_EQUAL(1, rs[0].ch);
  TEST_ASSERT_FALSE(rig->axes[1].channel.enabled());  // §6: disable, latch
  TEST_ASSERT_TRUE(rig->axes[0].channel.enabled());
  const Reply st = rig->ask("GET_STATUS");
  TEST_ASSERT_EQUAL_STRING("DRIVER", st.status[1].fault.c_str());
  assertNack(rig->ask("SET_POSITION", setPosition(1, 0.1)), "DRIVER");
  assertNack(rig->ask("ENABLE", ",\"ch\":1"), "DRIVER");
  assertAck(rig->ask("CLEAR_FAULT", ",\"ch\":1"));
  assertAck(rig->ask("ENABLE", ",\"ch\":1"));
}

// ---- A channel whose loop runs elsewhere (P5-T11's hook) ----------------------------------

namespace {

/// An IChannel that isn't a Channel: it forwards commands to a "drive" and
/// reports what the drive last said, like an ODrive over CAN would.
struct RemoteChannel : IChannel {
  bool begun = false, enabled = false, homed = false, fresh = false;
  Fault fault = Fault::None;
  int configured = 0, updates = 0;
  bool got_pid = false;
  double pos_cmd = 0.0, vel_cmd = 0.0;
  StopMode last_stop = StopMode::Decel;
  float pos = 0.25f;
  std::vector<std::pair<std::string, double>> gains_sent;

  bool begin() override {
    begun = true;
    enabled = false;
    return true;
  }
  Result configure(const Limits&, const PidGains* pid, StopMode) override {
    if (enabled) return Result::Config;
    ++configured;
    got_pid = pid != nullptr;
    return Result::Ok;
  }
  Result enable() override {
    if (fault != Fault::None) return Result::Faulted;
    enabled = true;
    return Result::Ok;
  }
  Result setPosition(double p, double) override {
    if (fault != Fault::None) return Result::Faulted;
    if (!enabled) return Result::NotEnabled;
    pos_cmd = p;
    return Result::Ok;
  }
  Result setVelocity(double v) override {
    if (fault != Fault::None) return Result::Faulted;
    if (!enabled) return Result::NotEnabled;
    vel_cmd = v;
    return Result::Ok;
  }
  void stop(StopMode mode) override {
    last_stop = mode;
    if (mode == StopMode::Disable) enabled = false;
  }
  void update(float) override { ++updates; }
  Result setZero(float p) override {
    pos = p;
    homed = true;
    return Result::Ok;
  }
  void raiseFault(Fault code) override {
    if (fault == Fault::None) {
      fault = code;
      fresh = true;
    }
    enabled = false;
  }
  void clearFault() override {
    fault = Fault::None;
    fresh = false;
  }
  bool takeNewFault(Fault& code) override {
    if (!fresh) return false;
    fresh = false;
    code = fault;
    return true;
  }
  ChannelState state() const override { return {enabled, homed, fault}; }
  float telemetry(Signal s) const override {
    switch (s) {
      case Signal::Position:
        return pos;
      case Signal::Velocity:
        return 0.5f;
      case Signal::Current:
        return 1.5f;
      default:
        return 0.0f;
    }
  }
  Result setGains(const GainSetting* g, uint8_t n) override {
    for (uint8_t i = 0; i < n; ++i) gains_sent.emplace_back(g[i].name, g[i].value);
    return Result::Ok;
  }
};

}  // namespace

void test_device_drives_any_ichannel() {
  static const char* const kOdrive[] = {"pos_gain", "vel_gain", "vel_integrator_gain"};
  ChannelInfo info = ChannelInfo::defaults();
  info.gains = {kOdrive, 3};
  RemoteChannel remote;
  std::unique_ptr<Rig> rig(new Rig(0, 250, false));
  TEST_ASSERT_TRUE(rig->device.addChannel(remote, info));
  TEST_ASSERT_TRUE(rig->device.begin(rig->link, rig->board));
  TEST_ASSERT_TRUE(remote.begun);

  rig->enableAll();
  TEST_ASSERT_TRUE(remote.enabled);
  const Reply caps = rig->ask("GET_CAPABILITIES");
  TEST_ASSERT_EQUAL_STRING("pid_tuning", caps.features[1].c_str());
  TEST_ASSERT_EQUAL_STRING("vel_integrator_gain", caps.cap_gains[0][2].c_str());

  assertNack(rig->ask("CONFIGURE_JOINT", configureWithoutPid(0)), "CONFIG");  // enabled
  assertAck(rig->ask("SET_POSITION", setPosition(0, 1.0)));
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 1.0, remote.pos_cmd);
  assertAck(rig->ask("SET_VELOCITY", ",\"ch\":0,\"vel\":-0.5"));
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, -0.5, remote.vel_cmd);

  const Reply fb = rig->ask("GET_FEEDBACK", ",\"ch\":0");
  TEST_ASSERT_DOUBLE_WITHIN(1e-6, 0.25, fb.pos);
  TEST_ASSERT_DOUBLE_WITHIN(1e-6, 0.5, fb.vel);
  TEST_ASSERT_DOUBLE_WITHIN(1e-6, 1.5, fb.cur);
  assertAck(rig->ask("SET_TELEMETRY", ",\"rate_hz\":100,\"fields\":[\"cur\",\"pos\"]"));
  runWithHeartbeats(*rig, 20);
  TEST_ASSERT_EQUAL(20, remote.updates);  // controlTick reaches it
  std::vector<Reply> rs = rig->take();
  TEST_ASSERT_TRUE(countType(rs, "TELEMETRY") >= 1);
  for (const Reply& r : rs) {
    if (r.t != "TELEMETRY") continue;
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, 1.5, r.d[0][0]);
    TEST_ASSERT_DOUBLE_WITHIN(1e-6, 0.25, r.d[0][1]);
  }

  // SET_GAINS reaches it with its own names, in the order sent.
  assertAck(rig->ask("SET_GAINS", gains(0, "\"vel_gain\":0.2,\"pos_gain\":25")));
  TEST_ASSERT_EQUAL(2, remote.gains_sent.size());
  TEST_ASSERT_EQUAL_STRING("vel_gain", remote.gains_sent[0].first.c_str());
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.2, remote.gains_sent[0].second);
  TEST_ASSERT_EQUAL_STRING("pos_gain", remote.gains_sent[1].first.c_str());
  assertNack(rig->ask("SET_GAINS", gains(0, "\"kp\":1")), "INVALID");
  TEST_ASSERT_EQUAL(2, remote.gains_sent.size());

  // A fault the drive reports is sent as FAULT once, then refuses motion.
  remote.raiseFault(Fault::Driver);
  rig->tick();
  rs = rig->take();
  TEST_ASSERT_EQUAL(1, countType(rs, "FAULT"));
  for (const Reply& r : rs) {
    if (r.t == "FAULT") TEST_ASSERT_EQUAL_STRING("DRIVER", r.code.c_str());
  }
  assertNack(rig->ask("SET_POSITION", setPosition(0, 0.0)), "DRIVER");
  assertAck(rig->ask("STOP", ",\"mode\":\"hold\""));
  TEST_ASSERT_EQUAL(StopMode::Hold, remote.last_stop);
  assertAck(rig->ask("CLEAR_FAULT"));
  assertAck(rig->ask("DISABLE"));
  TEST_ASSERT_EQUAL(StopMode::Disable, remote.last_stop);
  assertAck(rig->ask("CONFIGURE_JOINT", configureWithoutPid(0)));
  TEST_ASSERT_EQUAL(1, remote.configured);
  TEST_ASSERT_FALSE(remote.got_pid);
  assertAck(rig->ask("SET_ZERO", ",\"ch\":0,\"pos\":0.0"));
  TEST_ASSERT_TRUE(rig->ask("GET_STATUS").status[0].homed);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_hello_ack);
  RUN_TEST(test_hello_turns_telemetry_off);
  RUN_TEST(test_unsupported_version);
  RUN_TEST(test_capabilities_one_line);
  RUN_TEST(test_capabilities_span_lines_with_four_channels);
  RUN_TEST(test_status_states_and_channels);
  RUN_TEST(test_configure_joint);
  RUN_TEST(test_configure_joint_driver_settings);
  RUN_TEST(test_enable_disable_with_and_without_ch);
  RUN_TEST(test_set_position_moves_and_is_checked);
  RUN_TEST(test_set_velocity);
  RUN_TEST(test_limits_are_compared_in_double_before_narrowing);
  RUN_TEST(test_ack_false_gets_no_reply);
  RUN_TEST(test_get_feedback);
  RUN_TEST(test_set_telemetry_config_and_field_order);
  RUN_TEST(test_telemetry_rate_100hz_for_2s);
  RUN_TEST(test_heartbeat_gets_no_reply_and_keeps_the_watchdog_quiet);
  RUN_TEST(test_watchdog_fires_on_time_once_and_turns_telemetry_off);
  RUN_TEST(test_watchdog_waits_for_the_first_valid_message);
  RUN_TEST(test_stop_behind_50_messages_goes_first);
  RUN_TEST(test_stop_one_channel_discards_only_its_motion);
  RUN_TEST(test_stop_modes);
  RUN_TEST(test_fault_latches_until_clear_fault_and_enable);
  RUN_TEST(test_motion_is_refused_with_the_latched_fault_code);
  RUN_TEST(test_encoder_fault_is_reported_even_when_disabled);
  RUN_TEST(test_estop);
  RUN_TEST(test_set_zero);
  RUN_TEST(test_unknown_type_and_invalid);
  RUN_TEST(test_no_reply_without_a_readable_s_or_with_bad_framing);
  RUN_TEST(test_every_request_is_answered_in_the_same_poll);
  RUN_TEST(test_a_retried_request_is_answered_again);
  RUN_TEST(test_seven_channels_fit_one_line);
  RUN_TEST(test_a_full_queue_is_handled_in_order);
  RUN_TEST(test_lock_is_taken_by_control_tick_and_never_across_writes);
  RUN_TEST(test_set_up_rules);
  RUN_TEST(test_capabilities_list_gains_and_pid_tuning);
  RUN_TEST(test_capabilities_with_gains_span_lines_for_seven_channels);
  RUN_TEST(test_set_gains_while_enabled);
  RUN_TEST(test_set_gains_rules);
  RUN_TEST(test_set_gains_needs_pid_tuning_and_gains);
  RUN_TEST(test_set_up_rejects_bad_gain_lists);
  RUN_TEST(test_driver_fault);
  RUN_TEST(test_device_drives_any_ichannel);
  return UNITY_END();
}
