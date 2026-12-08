// ODriveChannel against simulated ODrives on a simulated CAN bus
// (PLAN-phase-5.md, Step 6 acceptance, P5-T11; ADR-0014).
//
// Two benches:
// - Bench: ODriveChannels driven directly (IChannel calls, update() at 1 kHz),
//   SimODrives on a SimCanBus. Every frame the channel sends is in the bus log.
// - DeviceBench: the same inside a RoboSimDevice, talking protocol v0 over a
//   memory transport with a clock the test moves: for the watchdog, STOP and
//   the CAN load with telemetry running.
#include <unity.h>

#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "RoboSimDevice.h"
#include "odrive/CanSimple.h"
#include "odrive/ODriveChannel.h"
#include "protocol/crc16.h"
#include "sim/SimCanBus.h"
#include "sim/SimODrive.h"

using namespace robosim;
namespace cs = robosim::cansimple;

namespace {

constexpr uint8_t kNode = 2;  // the owner's bench
constexpr float kDt = 0.001f;
constexpr float kTwoPiF = 6.28318530717958647692f;

// The drive tuning native_device uses (src/native_device/main.cpp): a stiffer
// position loop than the ODrive's default 20, so a stop settles in the time
// the conformance suite allows, and a little Coulomb friction.
SimODrive::Config driveConfig() {
  SimODrive::Config c;
  c.pos_gain = 40.0f;
  return c;
}
SimODrive::Plant drivePlant() {
  SimODrive::Plant p;
  p.friction = 2e-4f;
  return p;
}
ODriveChannel::Config channelConfig() {
  ODriveChannel::Config c;
  c.pos_gain = 40.0f;  // must match the drive (gains are the ODrive's, in its units)
  return c;
}

// ---- helpers on the frame log ---------------------------------------------------------

/// Host → ODrive frames logged from index `from` on.
std::vector<CanFrame> sent(const SimCanBus& bus, uint32_t from = 0) {
  std::vector<CanFrame> out;
  for (uint32_t i = from; i < bus.logSize(); ++i) {
    const SimCanBus::LogEntry& e = bus.logAt(i);
    if (e.dir == SimCanBus::Direction::HostToNodes) out.push_back(e.frame);
  }
  return out;
}

int count(const std::vector<CanFrame>& frames, uint8_t node, cs::Cmd cmd) {
  int n = 0;
  for (const CanFrame& f : frames) n += cs::is(f, node, cmd) ? 1 : 0;
  return n;
}

/// Index of the first frame for `node` with `cmd` at or after `from`, or -1.
int find(const std::vector<CanFrame>& frames, uint8_t node, cs::Cmd cmd, size_t from = 0) {
  for (size_t i = from; i < frames.size(); ++i) {
    if (cs::is(frames[i], node, cmd)) return static_cast<int>(i);
  }
  return -1;
}

uint32_t requestedState(const CanFrame& f) {
  uint32_t s = 0;
  TEST_ASSERT_TRUE(cs::decodeAxisState(f, &s));
  return s;
}

// ---- the channel bench ------------------------------------------------------------------

/// Two ODrives (nodes 2 and 3) and their channels on one simulated bus.
struct Bench {
  SimCanBus bus;
  ODriveBus odrives{bus};
  SimODrive drive0{bus, kNode, driveConfig(), drivePlant()};
  SimODrive drive1{bus, kNode + 1, driveConfig(), drivePlant()};
  ODriveChannel ch0{odrives, kNode, channelConfig()};
  ODriveChannel ch1{odrives, kNode + 1, channelConfig()};

  Bench() {
    TEST_ASSERT_TRUE(ch0.begin());
    TEST_ASSERT_TRUE(ch1.begin());
    run(0.3f);  // heartbeats and estimates come in
  }

  /// One control tick: the bus and the drives move, then the channels run.
  void tick() {
    bus.advance(kDt);
    ch0.update(kDt);
    ch1.update(kDt);
  }
  void run(float seconds) {
    const int n = static_cast<int>(std::lround(seconds / kDt));
    for (int i = 0; i < n; ++i) tick();
  }
  /// Run until `done` (at most `seconds`); the time it took, or -1.
  template <typename F>
  float runUntil(F done, float seconds) {
    const int n = static_cast<int>(std::lround(seconds / kDt));
    for (int i = 0; i < n; ++i) {
      tick();
      if (done()) return static_cast<float>(i + 1) * kDt;
    }
    return -1.0f;
  }
};

std::unique_ptr<Bench> bench() { return std::unique_ptr<Bench>(new Bench()); }

Limits fast() {
  Limits l;
  l.min = -20.0;
  l.max = 20.0;
  l.vel = 8.0;
  l.acc = 80.0;
  return l;
}

// ---- the device bench --------------------------------------------------------------------

struct ClockBoard : IBoard {
  uint64_t t_us = 1000000;
  uint64_t micros() override { return t_us; }
  const char* uid() override { return "TEST-ODRIVE"; }
};

struct Link : ITransport {
  std::string in;
  size_t in_pos = 0;
  std::string out;
  int available() override { return static_cast<int>(in.size() - in_pos); }
  int read() override { return in_pos < in.size() ? static_cast<uint8_t>(in[in_pos++]) : -1; }
  size_t write(const uint8_t* data, size_t length) override {
    out.append(reinterpret_cast<const char*>(data), length);
    return length;
  }
};

/// A RoboSimDevice with two ODrive channels, as `native_device --odrive 2` builds it.
struct DeviceBench {
  SimCanBus bus;
  ODriveBus odrives{bus};
  SimODrive drive0{bus, kNode, driveConfig(), drivePlant()};
  SimODrive drive1{bus, kNode + 1, driveConfig(), drivePlant()};
  ODriveChannel ch0{odrives, kNode, channelConfig()};
  ODriveChannel ch1{odrives, kNode + 1, channelConfig()};
  ClockBoard board;
  Link link;
  RoboSimDevice device{"test-odrive", "test-board", "0.0.1"};
  uint16_t s = 1;

  explicit DeviceBench(uint32_t watchdog_ms = 250) {
    TEST_ASSERT_TRUE(device.addChannel(ch0, ch0.channelInfo()));
    TEST_ASSERT_TRUE(device.addChannel(ch1, ch1.channelInfo()));
    device.setWatchdogMs(watchdog_ms);
    TEST_ASSERT_TRUE(device.begin(link, board));
    run(300);
  }

  void send(const char* type, const std::string& fields = "") {
    const std::string payload = "{\"v\":0,\"s\":" + std::to_string(s++) + ",\"t\":\"" + type +
                                "\"" + fields + "}";
    char crc[8];
    snprintf(crc, sizeof(crc), "*%04X\n", protocol::crc16(payload.data(), payload.size()));
    link.in += payload + crc;
  }
  /// One 1 ms step: the clock, the bus and the drives, controlTick, then poll().
  void tick() {
    board.t_us += 1000;
    bus.advance(kDt);
    device.controlTick(kDt);
    device.poll();
  }
  void run(int ms) {
    for (int i = 0; i < ms; ++i) tick();
  }
  /// Lines the device sent so far that contain `text`.
  int lines(const char* text) const {
    int n = 0;
    for (size_t at = 0; (at = link.out.find(text, at)) != std::string::npos; ++at) ++n;
    return n;
  }
};

std::unique_ptr<DeviceBench> deviceBench(uint32_t watchdog_ms = 250) {
  return std::unique_ptr<DeviceBench>(new DeviceBench(watchdog_ms));
}

}  // namespace

void setUp() {}
void tearDown() {}

// =========================================================================================
// Capabilities and set-up
// =========================================================================================

void test_capabilities_are_adr_0014s() {
  auto b = bench();
  const ChannelInfo info = b->ch0.channelInfo();
  TEST_ASSERT_EQUAL_UINT8(1, info.motor.count);
  TEST_ASSERT_EQUAL_STRING("odrive_can", info.motor.items[0]);
  TEST_ASSERT_EQUAL_UINT8(1, info.encoder.count);
  TEST_ASSERT_EQUAL_STRING("odrive", info.encoder.items[0]);
  TEST_ASSERT_EQUAL_UINT8(2, info.control.count);
  TEST_ASSERT_EQUAL_STRING("position", info.control.items[0]);
  TEST_ASSERT_EQUAL_STRING("velocity", info.control.items[1]);
  TEST_ASSERT_EQUAL_UINT8(4, info.telemetry_count);
  TEST_ASSERT_TRUE(info.telemetry[0] == protocol::TelemetryField::Pos);
  TEST_ASSERT_TRUE(info.telemetry[1] == protocol::TelemetryField::Vel);
  TEST_ASSERT_TRUE(info.telemetry[2] == protocol::TelemetryField::Err);
  TEST_ASSERT_TRUE(info.telemetry[3] == protocol::TelemetryField::Cur);
  TEST_ASSERT_EQUAL_UINT8(3, info.gains.count);
  TEST_ASSERT_EQUAL_STRING("pos_gain", info.gains.items[0]);
  TEST_ASSERT_EQUAL_STRING("vel_gain", info.gains.items[1]);
  TEST_ASSERT_EQUAL_STRING("vel_integrator_gain", info.gains.items[2]);
  TEST_ASSERT_NOT_NULL(info.settings);
}

void test_configure_joint_node_id_must_match() {
  auto b = bench();
  IDriverSettings* settings = b->ch0.channelInfo().settings;
  TEST_ASSERT_TRUE(settings->configure("{\"type\":\"odrive_can\",\"node_id\":2}", "{}"));
  TEST_ASSERT_TRUE(settings->configure("{\"type\":\"odrive_can\"}", "{}"));  // none: compiled in
  TEST_ASSERT_FALSE(settings->configure("{\"type\":\"odrive_can\",\"node_id\":3}", "{}"));
  TEST_ASSERT_FALSE(settings->configure("{\"type\":\"odrive_can\",\"node_id\":\"2\"}", "{}"));
  TEST_ASSERT_FALSE(settings->configure("{\"type\":\"odrive_can\",\"node_id\":2.5}", "{}"));
}

void test_a_profile_with_another_node_id_is_refused_at_connect_naming_both() {
  auto d = deviceBench(0);
  d->send("HELLO", ",\"host\":\"test\",\"protocols\":[0]");
  d->send("CONFIGURE_JOINT",
          ",\"ch\":0,\"motor\":{\"type\":\"odrive_can\",\"node_id\":3},"
          "\"encoder\":{\"type\":\"odrive\"},"
          "\"limits\":{\"min\":-10,\"max\":10,\"vel\":4,\"acc\":40},\"stop_mode\":\"decel\"");
  d->run(5);
  TEST_ASSERT_EQUAL_INT(1, d->lines("\"code\":\"CONFIG\""));
  TEST_ASSERT_EQUAL_INT(1, d->lines("channel 0: profile node_id 3, but this firmware drives node 2"));
}

void test_channels_built_on_an_icanbus_share_one_odrive_bus() {
  SimCanBus* bus = new SimCanBus();
  {
    SimODrive drive0(*bus, kNode, driveConfig(), drivePlant());
    SimODrive drive1(*bus, kNode + 1, driveConfig(), drivePlant());
    TEST_ASSERT_TRUE(bus->begin());  // the caller starts the bus (P5-T12's API)
    ODriveChannel a(*bus, kNode, channelConfig());
    ODriveChannel b(*bus, kNode + 1, channelConfig());
    TEST_ASSERT_TRUE(a.begin());
    TEST_ASSERT_TRUE(b.begin());
    for (int i = 0; i < 300; ++i) {
      bus->advance(kDt);
      a.update(kDt);
      b.update(kDt);
    }
    TEST_ASSERT_TRUE(a.online());
    TEST_ASSERT_TRUE(b.online());  // a's update() read b's frames too
    ODriveChannel twin(*bus, kNode);
    TEST_ASSERT_FALSE(twin.begin());
  }
  {
    // Every channel gone: the pool slot serves the next bus.
    SimCanBus other;
    ODriveChannel c(other, kNode);
    TEST_ASSERT_TRUE(c.begin());
  }
  delete bus;
  char msg[64];
  snprintf(msg, sizeof(msg), "sizeof(ODriveChannel) = %u B", static_cast<unsigned>(sizeof(ODriveChannel)));
  TEST_MESSAGE(msg);
  TEST_ASSERT_TRUE(sizeof(ODriveChannel) < 1024);  // P5-T12's joint slot
}

void test_a_node_id_is_taken_once_per_bus() {
  SimCanBus* bus = new SimCanBus();
  {
    ODriveBus odrives(*bus);
    ODriveChannel a(odrives, kNode);
    ODriveChannel twin(odrives, kNode);
    TEST_ASSERT_TRUE(a.begin());
    TEST_ASSERT_FALSE(twin.begin());
    TEST_ASSERT_EQUAL_UINT8(1, odrives.axisCount());
  }
  delete bus;
}

void test_begin_puts_the_axis_idle() {
  SimCanBus* bus = new SimCanBus();
  {
    ODriveBus odrives(*bus);
    SimODrive drive(*bus, kNode);
    ODriveChannel ch(odrives, kNode);
    // An earlier run left the axis in closed loop.
    bus->begin();
    bus->sendFromNode(cs::heartbeat(kNode, cs::Heartbeat{}));  // (anything: the bus is up)
    drive.onFrame(cs::setAxisState(kNode, cs::AxisState::ClosedLoopControl));
    TEST_ASSERT_TRUE(drive.state() == cs::AxisState::ClosedLoopControl);
    TEST_ASSERT_TRUE(ch.begin());
    bus->advance(kDt);
    TEST_ASSERT_TRUE(drive.state() == cs::AxisState::Idle);
  }
  delete bus;
}

// =========================================================================================
// Enable, moves, STOP
// =========================================================================================

void test_enable_sends_velocity_zero_before_closed_loop() {
  auto b = bench();
  b->drive0.setPosition(0.75f);  // turned by hand while idle
  b->run(0.05f);
  const uint32_t from = b->bus.logSize();
  TEST_ASSERT_TRUE(b->ch0.enable() == Result::Ok);
  const std::vector<CanFrame> f = sent(b->bus, from);
  // Set_Input_Vel 0 first, then the mode and Set_Input_Pos(here), then CLOSED_LOOP.
  TEST_ASSERT_TRUE(f.size() >= 4);
  TEST_ASSERT_TRUE(cs::is(f[0], kNode, cs::Cmd::SetInputVel));
  cs::InputVel vel;
  TEST_ASSERT_TRUE(cs::decode(f[0], &vel));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, vel.vel);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, vel.torque_ff);
  const int mode = find(f, kNode, cs::Cmd::SetControllerMode);
  const int pos = find(f, kNode, cs::Cmd::SetInputPos);
  const int state = find(f, kNode, cs::Cmd::SetAxisState);
  TEST_ASSERT_TRUE(mode > 0 && pos > mode && state > pos);
  cs::ControllerMode cm;
  TEST_ASSERT_TRUE(cs::decode(f[mode], &cm));
  TEST_ASSERT_TRUE(cm.control == cs::ControlMode::PositionControl);
  TEST_ASSERT_TRUE(cm.input == cs::InputMode::Passthrough);
  cs::InputPos in;
  TEST_ASSERT_TRUE(cs::decode(f[pos], &in));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.75f, in.pos);  // where the motor is: no jump
  TEST_ASSERT_EQUAL_FLOAT(0.0f, in.vel_ff);
  TEST_ASSERT_EQUAL_UINT32(static_cast<uint32_t>(cs::AxisState::ClosedLoopControl),
                           requestedState(f[state]));
  b->tick();
  TEST_ASSERT_TRUE(b->drive0.state() == cs::AxisState::ClosedLoopControl);
  b->run(0.5f);
  TEST_ASSERT_TRUE(b->ch0.state().enabled);
  TEST_ASSERT_TRUE(b->ch0.fault() == Fault::None);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.75f, b->drive0.position());  // held where it was
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.75f * kTwoPiF, b->ch0.position());
}

void test_a_position_move_reaches_its_target_within_1_percent() {
  auto b = bench();
  TEST_ASSERT_TRUE(b->ch0.configure(fast(), nullptr, StopMode::Decel) == Result::Ok);
  TEST_ASSERT_TRUE(b->ch0.enable() == Result::Ok);
  b->run(0.05f);
  const float target = 10.0f;  // rad at the motor
  TEST_ASSERT_TRUE(b->ch0.setPosition(target, INFINITY) == Result::Ok);
  float top = 0.0f;
  float worst_err = 0.0f;
  for (int i = 0; i < 2500; ++i) {
    b->tick();
    top = std::fmax(top, std::fabs(b->ch0.velocity()));
    worst_err = std::fmax(worst_err, std::fabs(b->ch0.error()));
  }
  TEST_ASSERT_TRUE(b->ch0.fault() == Fault::None);
  // Within 1 % of the move, as the channel and as the drive see it.
  TEST_ASSERT_FLOAT_WITHIN(0.01f * target, target, b->ch0.position());
  TEST_ASSERT_FLOAT_WITHIN(0.01f * target, target, b->drive0.position() * kTwoPiF);
  // In fact much closer: the ODrive holds the target in position control.
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, target, b->drive0.position() * kTwoPiF);
  TEST_ASSERT_TRUE(b->ch0.phase() == ODriveChannel::Phase::Hold);
  TEST_ASSERT_TRUE(b->drive0.controlMode() == cs::ControlMode::PositionControl);
  // It cruised at the configured speed, not above it.
  TEST_ASSERT_FLOAT_WITHIN(0.05f * 8.0f, 8.0f, top);
  TEST_ASSERT_TRUE(worst_err < 0.2f);
  char msg[96];
  snprintf(msg, sizeof(msg), "10 rad move: top speed %.3f rad/s, worst |err| %.4f rad", top,
           worst_err);
  TEST_MESSAGE(msg);
  // The other channel didn't move.
  TEST_ASSERT_EQUAL_FLOAT(0.0f, b->drive1.position());
}

void test_a_velocity_command_runs_at_speed_and_decel_stops_and_holds() {
  auto b = bench();
  TEST_ASSERT_TRUE(b->ch0.configure(fast(), nullptr, StopMode::Decel) == Result::Ok);
  TEST_ASSERT_TRUE(b->ch0.enable() == Result::Ok);
  TEST_ASSERT_TRUE(b->ch0.setVelocity(-4.0) == Result::Ok);
  b->run(0.3f);
  TEST_ASSERT_FLOAT_WITHIN(0.2f, -4.0f, b->ch0.velocity());
  TEST_ASSERT_TRUE(b->ch0.phase() == ODriveChannel::Phase::Stream);
  TEST_ASSERT_TRUE(b->drive0.controlMode() == cs::ControlMode::VelocityControl);
  b->ch0.stop(StopMode::Decel);
  b->run(0.4f);
  TEST_ASSERT_TRUE(b->ch0.state().enabled);
  TEST_ASSERT_TRUE(b->ch0.phase() == ODriveChannel::Phase::Hold);
  TEST_ASSERT_TRUE(b->drive0.state() == cs::AxisState::ClosedLoopControl);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.0f, b->ch0.velocity());
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, b->ch0.setpoint(), b->ch0.position());
}

void test_stop_disable_puts_the_axis_idle_within_one_tick() {
  auto b = bench();
  TEST_ASSERT_TRUE(b->ch0.enable() == Result::Ok);
  TEST_ASSERT_TRUE(b->ch0.setVelocity(3.0) == Result::Ok);
  b->run(0.2f);
  TEST_ASSERT_TRUE(b->drive0.state() == cs::AxisState::ClosedLoopControl);
  b->ch0.stop(StopMode::Disable);
  TEST_ASSERT_FALSE(b->ch0.state().enabled);
  b->tick();  // one control tick
  TEST_ASSERT_TRUE(b->drive0.state() == cs::AxisState::Idle);
  b->run(0.5f);
  TEST_ASSERT_TRUE(b->drive0.state() == cs::AxisState::Idle);
  TEST_ASSERT_TRUE(b->ch0.setPosition(0.0, INFINITY) == Result::NotEnabled);
}

void test_stop_disable_is_retried_when_the_queue_was_full() {
  auto b = bench();
  TEST_ASSERT_TRUE(b->ch0.enable() == Result::Ok);
  b->run(0.2f);
  b->bus.setBusOff(true);  // nothing can be queued
  b->ch0.stop(StopMode::Disable);
  b->bus.setBusOff(false);
  b->tick();  // the IDLE goes out now
  b->tick();
  TEST_ASSERT_TRUE(b->drive0.state() == cs::AxisState::Idle);
}

void test_a_disabled_channel_idles_an_axis_found_in_closed_loop() {
  auto b = bench();
  b->drive0.onFrame(cs::setAxisState(kNode, cs::AxisState::ClosedLoopControl));  // someone else
  TEST_ASSERT_TRUE(b->drive0.state() == cs::AxisState::ClosedLoopControl);
  b->run(0.25f);  // its next heartbeat says CLOSED_LOOP: the channel sends IDLE again
  TEST_ASSERT_TRUE(b->drive0.state() == cs::AxisState::Idle);
}

void test_limits_are_checked_before_anything_is_sent() {
  auto b = bench();
  TEST_ASSERT_TRUE(b->ch0.configure(fast(), nullptr, StopMode::Decel) == Result::Ok);
  TEST_ASSERT_TRUE(b->ch0.setPosition(1.0, INFINITY) == Result::NotEnabled);
  TEST_ASSERT_TRUE(b->ch0.enable() == Result::Ok);
  b->tick();
  const uint32_t from = b->bus.logSize();
  TEST_ASSERT_TRUE(b->ch0.setPosition(20.000001, INFINITY) == Result::Limit);
  TEST_ASSERT_TRUE(b->ch0.setVelocity(-8.0000001) == Result::Limit);
  TEST_ASSERT_TRUE(b->ch0.setPosition(NAN, INFINITY) == Result::Invalid);
  TEST_ASSERT_TRUE(b->ch0.configure(fast(), nullptr, StopMode::Decel) == Result::Config);
  TEST_ASSERT_EQUAL_UINT32(0, static_cast<uint32_t>(sent(b->bus, from).size()));
}

void test_driving_past_a_limit_decelerates_and_latches_limit() {
  auto b = bench();
  Limits l = fast();
  l.max = 3.0;
  TEST_ASSERT_TRUE(b->ch0.configure(l, nullptr, StopMode::Decel) == Result::Ok);
  TEST_ASSERT_TRUE(b->ch0.enable() == Result::Ok);
  TEST_ASSERT_TRUE(b->ch0.setVelocity(8.0) == Result::Ok);
  b->run(1.5f);
  TEST_ASSERT_TRUE(b->ch0.fault() == Fault::Limit);
  TEST_ASSERT_TRUE(b->ch0.state().enabled);  // LIMIT decelerates and holds
  TEST_ASSERT_TRUE(b->drive0.state() == cs::AxisState::ClosedLoopControl);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.0f, b->ch0.velocity());
  // Stopped past the limit by about the braking distance v²/2a = 0.4 rad.
  TEST_ASSERT_TRUE(b->ch0.position() < 3.0f + 0.4f + 0.1f);
}

void test_a_blocked_shaft_raises_following_error_and_idles() {
  auto b = bench();
  TEST_ASSERT_TRUE(b->ch0.enable() == Result::Ok);
  b->drive0.setBlocked(true);
  TEST_ASSERT_TRUE(b->ch0.setPosition(3.0, INFINITY) == Result::Ok);
  b->run(1.0f);
  TEST_ASSERT_TRUE(b->ch0.fault() == Fault::FollowingError);
  TEST_ASSERT_FALSE(b->ch0.state().enabled);
  TEST_ASSERT_TRUE(b->drive0.state() == cs::AxisState::Idle);
}

void test_set_zero_moves_the_reading_not_the_motor() {
  auto b = bench();
  TEST_ASSERT_TRUE(b->ch0.configure(fast(), nullptr, StopMode::Decel) == Result::Ok);
  TEST_ASSERT_TRUE(b->ch0.setZero(1.25f) == Result::Ok);
  TEST_ASSERT_EQUAL_FLOAT(1.25f, b->ch0.position());
  TEST_ASSERT_TRUE(b->ch0.state().homed);
  TEST_ASSERT_TRUE(b->ch0.enable() == Result::Ok);
  b->run(0.2f);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, b->drive0.position());  // turns
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 1.25f, b->ch0.position());
  TEST_ASSERT_TRUE(b->ch0.setPosition(1.25 + kTwoPiF, INFINITY) == Result::Ok);
  b->run(2.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 1.0f, b->drive0.position());  // one turn
}

// =========================================================================================
// DRIVER faults
// =========================================================================================

void test_a_heartbeat_with_an_axis_error_latches_driver() {
  auto b = bench();
  TEST_ASSERT_TRUE(b->ch0.enable() == Result::Ok);
  b->run(0.1f);
  b->drive0.injectAxisError(cs::axis_error::kMotorFailed);
  const float took = b->runUntil([&] { return b->ch0.fault() != Fault::None; }, 0.5f);
  TEST_ASSERT_TRUE(took > 0.0f && took <= 0.102f);  // the next heartbeat (every 100 ms)
  TEST_ASSERT_TRUE(b->ch0.fault() == Fault::Driver);
  TEST_ASSERT_FALSE(b->ch0.state().enabled);
  Fault f = Fault::None;
  TEST_ASSERT_TRUE(b->ch0.takeNewFault(f));
  TEST_ASSERT_TRUE(f == Fault::Driver);
  TEST_ASSERT_FALSE(b->ch0.takeNewFault(f));  // once
  TEST_ASSERT_TRUE(b->ch0.enable() == Result::Faulted);
  TEST_ASSERT_TRUE(b->ch1.fault() == Fault::None);  // the other axis carries on
}

void test_clear_fault_clears_the_odrives_error_too() {
  auto b = bench();
  b->drive0.injectAxisError(cs::axis_error::kDcBusUnderVoltage);  // while disabled
  b->run(0.2f);
  TEST_ASSERT_TRUE(b->ch0.fault() == Fault::Driver);  // a new error latches while disabled
  Fault f;
  TEST_ASSERT_TRUE(b->ch0.takeNewFault(f));
  const uint32_t from = b->bus.logSize();
  b->ch0.clearFault();
  TEST_ASSERT_EQUAL_INT(1, count(sent(b->bus, from), kNode, cs::Cmd::ClearErrors));
  b->run(0.3f);
  TEST_ASSERT_EQUAL_UINT32(0, b->drive0.axisError());
  TEST_ASSERT_TRUE(b->ch0.fault() == Fault::None);  // no stale heartbeat latched it again
  TEST_ASSERT_FALSE(b->ch0.takeNewFault(f));
  TEST_ASSERT_TRUE(b->ch0.enable() == Result::Ok);
  b->run(0.3f);
  TEST_ASSERT_TRUE(b->drive0.state() == cs::AxisState::ClosedLoopControl);
  TEST_ASSERT_TRUE(b->ch0.fault() == Fault::None);
}

void test_500_ms_without_a_heartbeat_while_enabled_is_driver() {
  auto b = bench();
  TEST_ASSERT_TRUE(b->ch0.enable() == Result::Ok);
  b->run(0.2f);
  b->drive0.setOnline(false);  // unplugged: no heartbeats, no replies
  const float took = b->runUntil([&] { return b->ch0.fault() != Fault::None; }, 2.0f);
  TEST_ASSERT_TRUE(b->ch0.fault() == Fault::Driver);
  // 500 ms after the last heartbeat, which came 0 to 100 ms before it went.
  TEST_ASSERT_TRUE(took >= 0.4f && took <= 0.502f);
  TEST_ASSERT_FALSE(b->ch0.state().enabled);
}

void test_a_silent_drive_isnt_a_fault_while_disabled() {
  auto b = bench();
  b->drive0.setOnline(false);
  b->run(1.5f);
  TEST_ASSERT_TRUE(b->ch0.fault() == Fault::None);
  TEST_ASSERT_FALSE(b->ch0.online());
  TEST_ASSERT_TRUE(b->ch0.enable() == Result::Ok);  // but enabling it is
  b->tick();
  TEST_ASSERT_TRUE(b->ch0.fault() == Fault::Driver);
}

void test_an_axis_that_wont_enter_closed_loop_is_driver() {
  auto b = bench();
  b->drive0.config().heartbeat_ms = 100;
  b->bus.dropEvery(1, SimCanBus::Applies::HostToNodes);  // the ODrive hears nothing
  TEST_ASSERT_TRUE(b->ch0.enable() == Result::Ok);
  b->drive1.setOnline(false);  // (only ch0 matters here)
  const float took = b->runUntil([&] { return b->ch0.fault() != Fault::None; }, 1.0f);
  TEST_ASSERT_TRUE(b->ch0.fault() == Fault::Driver);
  TEST_ASSERT_TRUE(took > 0.5f && took <= 0.61f);  // the first heartbeat after 500 ms
}

void test_a_bus_off_is_driver() {
  auto b = bench();
  TEST_ASSERT_TRUE(b->ch0.enable() == Result::Ok);
  b->run(0.1f);
  b->bus.setBusOff(true);
  b->tick();
  TEST_ASSERT_TRUE(b->ch0.fault() == Fault::Driver);
  TEST_ASSERT_FALSE(b->ch0.state().enabled);
}

// =========================================================================================
// Gains
// =========================================================================================

void test_set_gains_sends_one_pos_gain_and_one_vel_gains_frame() {
  auto b = bench();
  TEST_ASSERT_TRUE(b->ch0.configure(fast(), nullptr, StopMode::Decel) == Result::Ok);
  TEST_ASSERT_TRUE(b->ch0.enable() == Result::Ok);
  TEST_ASSERT_TRUE(b->ch0.setPosition(2.0, INFINITY) == Result::Ok);
  b->run(1.0f);
  const float target = b->ch0.target();
  uint32_t from = b->bus.logSize();
  const GainSetting all[] = {
      {"vel_integrator_gain", 0.5}, {"pos_gain", 30.0}, {"vel_gain", 0.25}};
  TEST_ASSERT_TRUE(b->ch0.setGains(all, 3) == Result::Ok);
  std::vector<CanFrame> f = sent(b->bus, from);
  TEST_ASSERT_EQUAL_INT(1, count(f, kNode, cs::Cmd::SetPosGain));
  TEST_ASSERT_EQUAL_INT(1, count(f, kNode, cs::Cmd::SetVelGains));
  TEST_ASSERT_EQUAL_UINT32(2, static_cast<uint32_t>(f.size()));  // nothing else
  float pos_gain = 0.0f;
  TEST_ASSERT_TRUE(cs::decodeF32(f[find(f, kNode, cs::Cmd::SetPosGain)], &pos_gain));
  TEST_ASSERT_EQUAL_FLOAT(30.0f, pos_gain);
  cs::VelGains vg;
  TEST_ASSERT_TRUE(cs::decode(f[find(f, kNode, cs::Cmd::SetVelGains)], &vg));
  TEST_ASSERT_EQUAL_FLOAT(0.25f, vg.vel_gain);
  TEST_ASSERT_EQUAL_FLOAT(0.5f, vg.vel_integrator_gain);
  b->run(0.5f);
  TEST_ASSERT_EQUAL_FLOAT(30.0f, b->drive0.config().pos_gain);
  TEST_ASSERT_EQUAL_FLOAT(0.25f, b->drive0.config().vel_gain);
  TEST_ASSERT_EQUAL_FLOAT(0.5f, b->drive0.config().vel_integrator_gain);
  // The target didn't move, nothing faulted, the axis holds.
  TEST_ASSERT_EQUAL_FLOAT(target, b->ch0.target());
  TEST_ASSERT_TRUE(b->ch0.fault() == Fault::None);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 2.0f, b->ch0.position());

  // One name: still one frame of each, with the others as they were.
  from = b->bus.logSize();
  const GainSetting one[] = {{"vel_gain", 0.3}};
  TEST_ASSERT_TRUE(b->ch0.setGains(one, 1) == Result::Ok);
  f = sent(b->bus, from);
  TEST_ASSERT_EQUAL_INT(1, count(f, kNode, cs::Cmd::SetPosGain));
  TEST_ASSERT_EQUAL_INT(1, count(f, kNode, cs::Cmd::SetVelGains));
  TEST_ASSERT_TRUE(cs::decodeF32(f[find(f, kNode, cs::Cmd::SetPosGain)], &pos_gain));
  TEST_ASSERT_EQUAL_FLOAT(30.0f, pos_gain);
  TEST_ASSERT_TRUE(cs::decode(f[find(f, kNode, cs::Cmd::SetVelGains)], &vg));
  TEST_ASSERT_EQUAL_FLOAT(0.3f, vg.vel_gain);
  TEST_ASSERT_EQUAL_FLOAT(0.5f, vg.vel_integrator_gain);
}

void test_set_gains_refuses_all_or_nothing() {
  auto b = bench();
  const uint32_t from = b->bus.logSize();
  const GainSetting unknown[] = {{"pos_gain", 30.0}, {"kp", 1.0}};
  TEST_ASSERT_TRUE(b->ch0.setGains(unknown, 2) == Result::Invalid);
  const GainSetting negative[] = {{"pos_gain", 30.0}, {"vel_gain", -0.1}};
  TEST_ASSERT_TRUE(b->ch0.setGains(negative, 2) == Result::Invalid);
  const GainSetting huge[] = {{"vel_gain", 1e300}};
  TEST_ASSERT_TRUE(b->ch0.setGains(huge, 1) == Result::Invalid);
  const std::vector<CanFrame> f = sent(b->bus, from);
  TEST_ASSERT_EQUAL_INT(0, count(f, kNode, cs::Cmd::SetPosGain));
  TEST_ASSERT_EQUAL_INT(0, count(f, kNode, cs::Cmd::SetVelGains));
  TEST_ASSERT_EQUAL_FLOAT(40.0f, b->ch0.posGain());  // unchanged
}

// =========================================================================================
// Ids, routing, the device
// =========================================================================================

void test_every_frame_for_node_2_has_id_node_shl_5_or_cmd() {
  auto b = bench();
  b->bus.clearLog();
  TEST_ASSERT_TRUE(b->ch0.configure(fast(), nullptr, StopMode::Decel) == Result::Ok);
  TEST_ASSERT_TRUE(b->ch0.enable() == Result::Ok);
  TEST_ASSERT_TRUE(b->ch0.setPosition(1.0, INFINITY) == Result::Ok);
  b->run(0.5f);
  const GainSetting g[] = {{"pos_gain", 25.0}};
  TEST_ASSERT_TRUE(b->ch0.setGains(g, 1) == Result::Ok);
  TEST_ASSERT_TRUE(b->ch0.setVelocity(1.0) == Result::Ok);
  b->run(0.2f);
  b->ch0.stop(StopMode::Decel);
  b->run(0.2f);
  b->ch0.stop(StopMode::Disable);
  b->drive0.injectAxisError(cs::axis_error::kEncoderFailed);
  b->run(0.2f);
  b->ch0.clearFault();
  b->run(0.1f);
  // Every command this test needs went out, each with id (2 << 5) | cmd.
  const std::vector<CanFrame> f = sent(b->bus);
  const cs::Cmd used[] = {cs::Cmd::SetAxisState,     cs::Cmd::GetEncoderEstimates,
                          cs::Cmd::SetControllerMode, cs::Cmd::SetInputPos,
                          cs::Cmd::SetInputVel,       cs::Cmd::GetIq,
                          cs::Cmd::ClearErrors,       cs::Cmd::SetPosGain,
                          cs::Cmd::SetVelGains};
  for (cs::Cmd cmd : used) {
    TEST_ASSERT_TRUE_MESSAGE(count(f, kNode, cmd) > 0, "a command was never sent");
  }
  int for_node2 = 0;
  for (const CanFrame& frame : f) {
    TEST_ASSERT_FALSE(frame.extended);
    const uint8_t node = cs::nodeOf(frame.id);
    TEST_ASSERT_TRUE(node == kNode || node == kNode + 1);
    if (node == kNode) {
      ++for_node2;
      TEST_ASSERT_EQUAL_HEX32((2u << 5) | cs::cmdOf(frame.id), frame.id);
      TEST_ASSERT_TRUE(frame.id >= 0x40 && frame.id <= 0x5F);
    }
  }
  TEST_ASSERT_TRUE(for_node2 > 100);
}

void test_two_channels_get_their_own_frames() {
  auto b = bench();
  TEST_ASSERT_TRUE(b->ch0.configure(fast(), nullptr, StopMode::Decel) == Result::Ok);
  TEST_ASSERT_TRUE(b->ch1.configure(fast(), nullptr, StopMode::Decel) == Result::Ok);
  TEST_ASSERT_TRUE(b->ch0.enable() == Result::Ok);
  TEST_ASSERT_TRUE(b->ch1.enable() == Result::Ok);
  TEST_ASSERT_TRUE(b->ch0.setPosition(3.0, INFINITY) == Result::Ok);
  TEST_ASSERT_TRUE(b->ch1.setPosition(-2.0, INFINITY) == Result::Ok);
  b->run(2.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 3.0f, b->drive0.position() * kTwoPiF);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, -2.0f, b->drive1.position() * kTwoPiF);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 3.0f, b->ch0.position());
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, -2.0f, b->ch1.position());
  TEST_ASSERT_EQUAL_UINT32(0, b->odrives.unclaimed());
}

void test_the_watchdog_idles_the_axis_within_watchdog_ms_plus_10_percent() {
  auto d = deviceBench(250);
  d->send("HELLO", ",\"host\":\"test\",\"protocols\":[0]");
  d->send("CONFIGURE_JOINT",
          ",\"ch\":0,\"motor\":{\"type\":\"odrive_can\",\"node_id\":2},"
          "\"encoder\":{\"type\":\"odrive\"},"
          "\"limits\":{\"min\":-10,\"max\":10,\"vel\":4,\"acc\":40},\"stop_mode\":\"disable\"");
  d->send("ENABLE", ",\"ch\":0");
  d->send("SET_VELOCITY", ",\"ch\":0,\"vel\":2.0");
  d->tick();  // the last message from the host
  TEST_ASSERT_EQUAL_INT(0, d->lines("\"NACK\""));
  TEST_ASSERT_TRUE(d->ch0.state().enabled);
  int fault_ms = -1;
  int idle_ms = -1;
  for (int ms = 1; ms <= 400; ++ms) {
    d->tick();
    if (fault_ms < 0 && d->lines("\"FAULT\"") > 0) fault_ms = ms;
    if (idle_ms < 0 && d->drive0.state() == cs::AxisState::Idle) idle_ms = ms;
  }
  char msg[96];
  snprintf(msg, sizeof(msg), "watchdog 250 ms: FAULT after %d ms, axis IDLE after %d ms", fault_ms,
           idle_ms);
  TEST_MESSAGE(msg);
  TEST_ASSERT_TRUE(fault_ms >= 250 && fault_ms <= 275);
  TEST_ASSERT_TRUE(idle_ms >= fault_ms && idle_ms <= fault_ms + 1);  // within one tick
  TEST_ASSERT_EQUAL_INT(1, d->lines("\"code\":\"WATCHDOG\""));
  TEST_ASSERT_TRUE(d->ch0.fault() == Fault::Watchdog);
  TEST_ASSERT_FALSE(d->ch0.state().enabled);
}

void test_the_watchdog_with_stop_mode_decel_ramps_down_and_holds() {
  auto d = deviceBench(250);
  d->send("HELLO", ",\"host\":\"test\",\"protocols\":[0]");
  d->send("ENABLE", ",\"ch\":0");
  d->send("SET_VELOCITY", ",\"ch\":0,\"vel\":2.0");
  d->tick();
  d->run(600);  // silence: 250 ms, then 67 ms of ramp (2 rad/s at the default 30 rad/s²)
  TEST_ASSERT_TRUE(d->ch0.fault() == Fault::Watchdog);
  TEST_ASSERT_TRUE(d->ch0.state().enabled);  // decel: stopped, holding (as every channel)
  TEST_ASSERT_TRUE(d->drive0.state() == cs::AxisState::ClosedLoopControl);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.0f, d->ch0.velocity());
}

void test_stop_disable_from_the_host_idles_the_axis_within_one_tick() {
  auto d = deviceBench(250);
  d->send("HELLO", ",\"host\":\"test\",\"protocols\":[0]");
  d->send("ENABLE");
  d->send("SET_VELOCITY", ",\"ch\":1,\"vel\":2.0");
  d->run(200);
  d->send("HEARTBEAT");
  d->run(50);
  TEST_ASSERT_TRUE(d->drive1.state() == cs::AxisState::ClosedLoopControl);
  d->send("STOP", ",\"mode\":\"disable\"");
  d->device.poll();  // the STOP is handled
  d->tick();         // one control tick
  TEST_ASSERT_TRUE(d->drive0.state() == cs::AxisState::Idle);
  TEST_ASSERT_TRUE(d->drive1.state() == cs::AxisState::Idle);
}

void test_can_load_at_100_hz_telemetry_and_setpoints_2_axes_is_under_40_percent() {
  auto d = deviceBench(250);
  d->send("HELLO", ",\"host\":\"test\",\"protocols\":[0]");
  d->send("SET_TELEMETRY", ",\"rate_hz\":100,\"fields\":[\"pos\",\"vel\",\"err\",\"cur\"]");
  d->send("ENABLE");
  d->send("SET_VELOCITY", ",\"ch\":0,\"vel\":3.0");
  d->send("SET_VELOCITY", ",\"ch\":1,\"vel\":-3.0");
  for (int i = 0; i < 20; ++i) {  // 2 s, heartbeats from the host every 100 ms
    d->send("HEARTBEAT");
    d->run(100);
  }
  TEST_ASSERT_TRUE(d->ch0.state().enabled && d->ch1.state().enabled);
  TEST_ASSERT_TRUE(d->ch0.fault() == Fault::None && d->ch1.fault() == Fault::None);
  TEST_ASSERT_TRUE(d->lines("\"TELEMETRY\"") > 150);
  const uint32_t to = d->bus.nowUs();
  const uint32_t from = to - 1000000u;  // the last second, both axes moving
  const double load = d->bus.busLoad(from, to, 250000);
  // The frames of that second, by command, for the message.
  int hb = 0, setpoints = 0, requests = 0, replies = 0;
  for (uint32_t i = 0; i < d->bus.logSize(); ++i) {
    const SimCanBus::LogEntry& e = d->bus.logAt(i);
    if (e.t_us < from || e.t_us >= to) continue;
    const uint8_t cmd = cs::cmdOf(e.frame.id);
    if (cmd == static_cast<uint8_t>(cs::Cmd::Heartbeat)) {
      ++hb;
    } else if (e.frame.rtr) {
      ++requests;
    } else if (e.dir == SimCanBus::Direction::NodesToHost) {
      ++replies;
    } else {
      ++setpoints;
    }
  }
  char msg[160];
  snprintf(msg, sizeof(msg),
           "CAN load, 2 axes, 250 kbit/s, 1 s: %.1f %% (%d setpoints, %d requests, %d replies, "
           "%d heartbeats)",
           load * 100.0, setpoints, requests, replies, hb);
  TEST_MESSAGE(msg);
  TEST_ASSERT_TRUE(setpoints >= 2 * 99);  // 100 Hz per axis
  TEST_ASSERT_TRUE(load <= 0.40);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_capabilities_are_adr_0014s);
  RUN_TEST(test_configure_joint_node_id_must_match);
  RUN_TEST(test_a_profile_with_another_node_id_is_refused_at_connect_naming_both);
  RUN_TEST(test_channels_built_on_an_icanbus_share_one_odrive_bus);
  RUN_TEST(test_a_node_id_is_taken_once_per_bus);
  RUN_TEST(test_begin_puts_the_axis_idle);
  RUN_TEST(test_enable_sends_velocity_zero_before_closed_loop);
  RUN_TEST(test_a_position_move_reaches_its_target_within_1_percent);
  RUN_TEST(test_a_velocity_command_runs_at_speed_and_decel_stops_and_holds);
  RUN_TEST(test_stop_disable_puts_the_axis_idle_within_one_tick);
  RUN_TEST(test_stop_disable_is_retried_when_the_queue_was_full);
  RUN_TEST(test_a_disabled_channel_idles_an_axis_found_in_closed_loop);
  RUN_TEST(test_limits_are_checked_before_anything_is_sent);
  RUN_TEST(test_driving_past_a_limit_decelerates_and_latches_limit);
  RUN_TEST(test_a_blocked_shaft_raises_following_error_and_idles);
  RUN_TEST(test_set_zero_moves_the_reading_not_the_motor);
  RUN_TEST(test_a_heartbeat_with_an_axis_error_latches_driver);
  RUN_TEST(test_clear_fault_clears_the_odrives_error_too);
  RUN_TEST(test_500_ms_without_a_heartbeat_while_enabled_is_driver);
  RUN_TEST(test_a_silent_drive_isnt_a_fault_while_disabled);
  RUN_TEST(test_an_axis_that_wont_enter_closed_loop_is_driver);
  RUN_TEST(test_a_bus_off_is_driver);
  RUN_TEST(test_set_gains_sends_one_pos_gain_and_one_vel_gains_frame);
  RUN_TEST(test_set_gains_refuses_all_or_nothing);
  RUN_TEST(test_every_frame_for_node_2_has_id_node_shl_5_or_cmd);
  RUN_TEST(test_two_channels_get_their_own_frames);
  RUN_TEST(test_the_watchdog_idles_the_axis_within_watchdog_ms_plus_10_percent);
  RUN_TEST(test_the_watchdog_with_stop_mode_decel_ramps_down_and_holds);
  RUN_TEST(test_stop_disable_from_the_host_idles_the_axis_within_one_tick);
  RUN_TEST(test_can_load_at_100_hz_telemetry_and_setpoints_2_axes_is_under_40_percent);
  return UNITY_END();
}
