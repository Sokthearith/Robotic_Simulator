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
#include "can/CanTxFifo.h"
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
  c.gains_known = true;
  c.current_limit = 10.0f;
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
  ODriveChannel ch0;
  ODriveChannel ch1;
  ClockBoard board;
  Link link;
  RoboSimDevice device{"test-odrive", "test-board", "0.0.1"};
  uint16_t s = 1;

  explicit DeviceBench(uint32_t watchdog_ms = 250,
                       const ODriveChannel::Config& config = channelConfig())
      : ch0(odrives, kNode, config), ch1(odrives, kNode + 1, config) {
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

std::unique_ptr<DeviceBench> deviceBench(uint32_t watchdog_ms = 250,
                                         const ODriveChannel::Config& config = channelConfig()) {
  return std::unique_ptr<DeviceBench>(new DeviceBench(watchdog_ms, config));
}

// ---- one channel behind another back end ------------------------------------------------

/// An ICanBus over a SimCanBus that can refuse frames, as a full transmit
/// queue does: the next `refuse_count` frames with command `refuse_cmd`.
struct FlakyBus : ICanBus {
  SimCanBus& sim;
  cs::Cmd refuse_cmd = cs::Cmd::SetInputPos;
  int refuse_count = 0;
  int refused = 0;
  explicit FlakyBus(SimCanBus& s) : sim(s) {}
  bool begin() override { return sim.begin(); }
  bool send(const CanFrame& f) override {
    if (refuse_count > 0 && cs::is(f, kNode, refuse_cmd)) {
      --refuse_count;
      ++refused;
      return false;
    }
    return sim.send(f);
  }
  bool receive(CanFrame* f) override { return sim.receive(f); }
  bool healthy() const override { return sim.healthy(); }
  CanBusStats stats() const override { return sim.stats(); }
};

/// What Mcp2515CanBus does, over a SimCanBus modelling the controller: an
/// ordered software queue (CanTxFifo) feeding one transmit buffer, pumped in
/// send() and receive(). `sent` is every frame in the order send() took it.
struct Mcp2515Like : ICanBus {
  SimCanBus& sim;
  CanTxFifo fifo;
  std::vector<CanFrame> sent;
  int refused = 0;
  explicit Mcp2515Like(SimCanBus& s) : sim(s) {}
  bool begin() override {
    fifo.clear();
    return sim.begin();
  }
  bool send(const CanFrame& f) override {
    if (!fifo.push(f)) {
      ++refused;
      return false;
    }
    sent.push_back(f);
    pump();
    return true;
  }
  void pump() {
    while (!fifo.empty() && sim.txBusy() == 0) {
      sim.send(*fifo.front());
      fifo.pop();
    }
  }
  bool receive(CanFrame* f) override {
    pump();
    return sim.receive(f);
  }
  bool sendFirst(const CanFrame& f) override {
    if (!fifo.pushFront(f)) {
      ++refused;
      return false;
    }
    sent.push_back(f);
    pump();
    return true;
  }
  /// As Mcp2515CanBus: the queue, then the frame in the buffer (TXREQ cleared).
  uint8_t dropPending(uint32_t mask, uint32_t match) override {
    return static_cast<uint8_t>(fifo.removeMatching(mask, match) + sim.dropPending(mask, match));
  }
  bool healthy() const override { return sim.healthy(); }
  CanBusStats stats() const override { return sim.stats(); }
};

/// The channel's default Config but for the current limit, which has none.
ODriveChannel::Config soloConfig() {
  ODriveChannel::Config c;
  c.current_limit = 10.0f;
  return c;
}

/// The ODrive 0.5 defaults (pos_gain 20, no friction), one channel on node 2
/// behind the back end `Can`, with the channel's default Config.
template <typename Can>
struct SoloBench {
  SimCanBus sim;
  Can can{sim};
  ODriveBus odrives{can};
  SimODrive drive{sim, kNode};
  ODriveChannel ch{odrives, kNode, soloConfig()};
  explicit SoloBench(const SimCanBus::TxModel& tx = SimCanBus::TxModel{}) {
    sim.setTxModel(tx);
    TEST_ASSERT_TRUE(ch.begin());
    run(0.3f);
  }
  void tick() {
    sim.advance(kDt);
    ch.update(kDt);
  }
  void run(float seconds) {
    const int n = static_cast<int>(std::lround(seconds / kDt));
    for (int i = 0; i < n; ++i) tick();
  }
};

template <typename Can>
std::unique_ptr<SoloBench<Can>> soloBench(const SimCanBus::TxModel& tx = SimCanBus::TxModel{}) {
  return std::unique_ptr<SoloBench<Can>>(new SoloBench<Can>(tx));
}

/// An MCP2515 at 250 kbit/s: three buffers, equal priorities highest number
/// first, an 8-byte frame about 0.5 ms on the wire.
SimCanBus::TxModel mcp2515() {
  SimCanBus::TxModel m;
  m.buffers = 3;
  m.frame_us = 500;
  m.highest_first = true;
  return m;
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
  TEST_ASSERT_FALSE(settings->configure("{\"type\":\"odrive_can\",\"node_id\":null}", "{}"));
  TEST_ASSERT_FALSE(settings->configure("{\"type\":\"odrive_can\",\"node_id\":[2]}", "{}"));
  TEST_ASSERT_FALSE(
      settings->configure("{\"type\":\"odrive_can\",\"node_id\":{\"id\":2}}", "{}"));
  TEST_ASSERT_FALSE(settings->configure("{\"type\":\"odrive_can\",\"node_id\":true}", "{}"));
  TEST_ASSERT_EQUAL_STRING("node_id must be an integer (this firmware drives node 2)",
                           settings->refusal());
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
  // Set_Input_Vel 0 first, then Set_Input_Pos(here) BEFORE the mode (no position
  // loop on a stale input), Set_Limits, then CLOSED_LOOP.
  TEST_ASSERT_TRUE(f.size() >= 5);
  TEST_ASSERT_TRUE(cs::is(f[0], kNode, cs::Cmd::SetInputVel));
  cs::InputVel vel;
  TEST_ASSERT_TRUE(cs::decode(f[0], &vel));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, vel.vel);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, vel.torque_ff);
  const int mode = find(f, kNode, cs::Cmd::SetControllerMode);
  const int pos = find(f, kNode, cs::Cmd::SetInputPos);
  const int limits = find(f, kNode, cs::Cmd::SetLimits);
  const int state = find(f, kNode, cs::Cmd::SetAxisState);
  TEST_ASSERT_TRUE(pos > 0 && mode > pos && limits > mode && state > limits);
  cs::DriveLimits dl;
  TEST_ASSERT_TRUE(cs::decode(f[limits], &dl));
  // The default limits' 6 rad/s × 1.25, in turns/s; Config's current limit.
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 6.0f * 1.25f / kTwoPiF, dl.vel_limit);
  TEST_ASSERT_EQUAL_FLOAT(10.0f, dl.current_limit);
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
  // Streamed as positions: the drive stays in position control.
  TEST_ASSERT_TRUE(b->drive0.controlMode() == cs::ControlMode::PositionControl);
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
  // But enabling it is (SAFETY.md rule 1), and nothing goes out for it.
  const uint32_t from = b->bus.logSize();
  TEST_ASSERT_TRUE(b->ch0.enable() == Result::Faulted);
  TEST_ASSERT_TRUE(b->ch0.fault() == Fault::Driver);
  TEST_ASSERT_FALSE(b->ch0.state().enabled);
  TEST_ASSERT_EQUAL_STRING("the ODrive (node 2) isn't answering: no heartbeat for 500 ms",
                           b->ch0.refusal());
  b->tick();
  const std::vector<CanFrame> f = sent(b->bus, from);
  TEST_ASSERT_EQUAL_INT(0, count(f, kNode, cs::Cmd::SetControllerMode));
  TEST_ASSERT_EQUAL_INT(0, count(f, kNode, cs::Cmd::SetInputPos));
  for (const CanFrame& frame : f) {
    if (cs::is(frame, kNode, cs::Cmd::SetAxisState)) {
      TEST_ASSERT_EQUAL_UINT32(static_cast<uint32_t>(cs::AxisState::Idle), requestedState(frame));
    }
  }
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
                          cs::Cmd::SetVelGains,       cs::Cmd::SetLimits};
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

/// The CAN load of the last second of a 2 s run, both axes moving (setpoints
/// streamed every stream_period_ms), 100 Hz telemetry. `encoder_ms` > 0: the
/// ODrives also send their encoder estimates unasked at that period.
double canLoad(uint32_t encoder_ms, int* setpoints_out, int* requests_out) {
  auto d = deviceBench(250);
  d->drive0.config().encoder_ms = encoder_ms;
  d->drive1.config().encoder_ms = encoder_ms;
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
  // The frames of that second, by kind, for the message.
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
  char msg[200];
  snprintf(msg, sizeof(msg),
           "CAN load, 2 axes moving, 250 kbit/s, encoder_ms %u, 1 s: %.1f %% (%d setpoints, "
           "%d requests, %d replies and cyclic estimates, %d heartbeats)",
           static_cast<unsigned>(encoder_ms), load * 100.0, setpoints, requests, replies, hb);
  TEST_MESSAGE(msg);
  *setpoints_out = setpoints;
  *requests_out = requests;
  return load;
}

void test_can_load_streaming_2_axes_with_100_hz_telemetry_is_under_40_percent() {
  int setpoints = 0, requests = 0;
  const double load = canLoad(0, &setpoints, &requests);
  TEST_ASSERT_TRUE(setpoints >= 2 * 199);  // 200 Hz per axis while moving
  TEST_ASSERT_TRUE(requests >= 2 * 109);   // estimates at 100 Hz, Iq at 10 Hz
  TEST_ASSERT_TRUE(load <= 0.40);
}

void test_can_load_with_the_odrives_own_10_ms_estimates_is_under_40_percent() {
  // ODrives set to send their estimates themselves (encoder_rate_ms 10): the
  // channel stops asking, and the load is about the same.
  int setpoints = 0, requests = 0;
  const double load = canLoad(10, &setpoints, &requests);
  TEST_ASSERT_TRUE(setpoints >= 2 * 199);
  TEST_ASSERT_TRUE(requests <= 2 * 11);  // only Get_Iq
  TEST_ASSERT_TRUE(load <= 0.40);
}

// =========================================================================================
// Review fixes (PR #94): frame order, no mode switch, restarts, a dead ESP32
// =========================================================================================

void test_after_enable_no_controller_mode_is_ever_sent() {
  // Hold and Stream are both POSITION_CONTROL: the end of a move is one more
  // Set_Input_Pos, never a mode switch with a stale input position.
  auto b = soloBench<FlakyBus>();
  TEST_ASSERT_TRUE(b->ch.configure(fast(), nullptr, StopMode::Decel) == Result::Ok);
  TEST_ASSERT_TRUE(b->ch.enable() == Result::Ok);
  b->run(0.05f);
  const uint32_t from = b->sim.logSize();
  TEST_ASSERT_TRUE(b->ch.setPosition(10.0, INFINITY) == Result::Ok);
  ODriveChannel::Phase last = b->ch.phase();
  int ends = 0;
  for (int i = 0; i < 3000; ++i) {
    const uint32_t before = b->sim.logSize();
    b->tick();
    if (last == ODriveChannel::Phase::Stream && b->ch.phase() == ODriveChannel::Phase::Hold) {
      // That tick's first frame for the axis is the final input position.
      const std::vector<CanFrame> f = sent(b->sim, before);
      const int pos = find(f, kNode, cs::Cmd::SetInputPos);
      TEST_ASSERT_TRUE(pos >= 0);
      cs::InputPos in;
      TEST_ASSERT_TRUE(cs::decode(f[pos], &in));
      TEST_ASSERT_FLOAT_WITHIN(1e-4f, 10.0f / kTwoPiF, in.pos);
      TEST_ASSERT_EQUAL_FLOAT(0.0f, in.vel_ff);
      ++ends;
    }
    last = b->ch.phase();
  }
  TEST_ASSERT_EQUAL_INT(1, ends);
  TEST_ASSERT_TRUE(b->ch.setVelocity(4.0) == Result::Ok);
  b->run(0.3f);
  b->ch.stop(StopMode::Decel);
  b->run(0.5f);
  const std::vector<CanFrame> f = sent(b->sim, from);
  TEST_ASSERT_EQUAL_INT(0, count(f, kNode, cs::Cmd::SetControllerMode));
  TEST_ASSERT_EQUAL_INT(0, count(f, kNode, cs::Cmd::SetInputVel));
  TEST_ASSERT_TRUE(b->drive.controlMode() == cs::ControlMode::PositionControl);
  TEST_ASSERT_TRUE(b->ch.fault() == Fault::None);
}

void test_a_refused_input_pos_at_the_end_of_a_move_never_reverses_the_motor() {
  // The reviewer's probe: the Set_Input_Pos of the Stream -> Hold tick isn't
  // queued (TX full). Run once to find that tick, then again refusing every
  // Set_Input_Pos from 3 ticks before it to 10 ticks after.
  int end_tick = -1;
  {
    auto b = soloBench<FlakyBus>();
    TEST_ASSERT_TRUE(b->ch.configure(fast(), nullptr, StopMode::Decel) == Result::Ok);
    TEST_ASSERT_TRUE(b->ch.enable() == Result::Ok);
    b->run(0.05f);
    TEST_ASSERT_TRUE(b->ch.setPosition(10.0, INFINITY) == Result::Ok);
    for (int i = 0; i < 3000 && end_tick < 0; ++i) {
      b->tick();
      if (b->ch.phase() == ODriveChannel::Phase::Hold) end_tick = i;
    }
  }
  TEST_ASSERT_TRUE(end_tick > 0);
  auto b = soloBench<FlakyBus>();
  TEST_ASSERT_TRUE(b->ch.configure(fast(), nullptr, StopMode::Decel) == Result::Ok);
  TEST_ASSERT_TRUE(b->ch.enable() == Result::Ok);
  b->run(0.05f);
  TEST_ASSERT_TRUE(b->ch.setPosition(10.0, INFINITY) == Result::Ok);
  float min_vel = 1e9f;
  for (int i = 0; i < 3000; ++i) {
    b->can.refuse_count = (i >= end_tick - 3 && i <= end_tick + 10) ? 1000 : 0;
    b->tick();
    if (i > 100) min_vel = std::fmin(min_vel, b->drive.velocity() * kTwoPiF);
  }
  char msg[120];
  snprintf(msg, sizeof(msg), "refused %d Set_Input_Pos; min motor vel %.3f rad/s",
           b->can.refused, min_vel);
  TEST_MESSAGE(msg);
  TEST_ASSERT_TRUE(b->can.refused > 0);
  TEST_ASSERT_TRUE_MESSAGE(min_vel > -0.5f, "the motor reversed toward a stale position");
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 10.0f, b->ch.position());
  TEST_ASSERT_TRUE(b->ch.fault() == Fault::None);
}

void test_enable_resumes_from_the_first_frame_not_queued() {
  auto b = soloBench<FlakyBus>();
  b->can.refuse_cmd = cs::Cmd::SetControllerMode;  // the third of five
  b->can.refuse_count = 2;
  const uint32_t from = b->sim.logSize();
  TEST_ASSERT_TRUE(b->ch.enable() == Result::Ok);
  TEST_ASSERT_TRUE(b->ch.enabling());
  b->tick();
  TEST_ASSERT_TRUE(b->ch.enabling());
  b->tick();
  TEST_ASSERT_FALSE(b->ch.enabling());
  b->run(0.2f);
  // Each frame once, in order: nothing before the refusal sent twice.
  const std::vector<CanFrame> f = sent(b->sim, from);
  std::vector<CanFrame> commands;  // without the feedback requests
  for (const CanFrame& frame : f) {
    if (!frame.rtr) commands.push_back(frame);
  }
  const cs::Cmd order[] = {cs::Cmd::SetInputVel, cs::Cmd::SetInputPos, cs::Cmd::SetControllerMode,
                           cs::Cmd::SetLimits, cs::Cmd::SetAxisState};
  TEST_ASSERT_TRUE(commands.size() >= 5);
  for (size_t k = 0; k < 5; ++k) {
    TEST_ASSERT_TRUE(cs::is(commands[k], kNode, order[k]));
  }
  TEST_ASSERT_EQUAL_INT(1, count(f, kNode, cs::Cmd::SetInputVel));
  TEST_ASSERT_EQUAL_INT(1, count(f, kNode, cs::Cmd::SetControllerMode));
  TEST_ASSERT_EQUAL_INT(1, count(f, kNode, cs::Cmd::SetLimits));
  TEST_ASSERT_TRUE(b->drive.state() == cs::AxisState::ClosedLoopControl);
  TEST_ASSERT_TRUE(b->ch.fault() == Fault::None);
}

void test_an_odrive_restart_latches_driver_and_clears_homed_and_the_offset() {
  // The reviewer's probe: the E-stop cuts the ODrive's supply, the ESP32 stays
  // up; the drive boots with its count started over.
  auto b = soloBench<FlakyBus>();
  TEST_ASSERT_TRUE(b->ch.setZero(1.0f) == Result::Ok);
  TEST_ASSERT_TRUE(b->ch.homed());
  b->drive.setPosition(5.0f);
  b->run(0.1f);
  b->drive.setOnline(false);  // power cut
  b->run(1.0f);
  TEST_ASSERT_TRUE(b->ch.fault() == Fault::None);  // disabled: silence alone isn't a fault
  b->drive.setPosition(0.25f);  // boots
  b->drive.setOnline(true);
  b->run(0.3f);
  TEST_ASSERT_EQUAL_UINT32(1, b->ch.restarts());
  TEST_ASSERT_TRUE(b->ch.fault() == Fault::Driver);
  TEST_ASSERT_FALSE(b->ch.homed());
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.25f * kTwoPiF, b->ch.position());  // no old offset
  TEST_ASSERT_TRUE(b->ch.enable() == Result::Faulted);  // until CLEAR_FAULT
  b->ch.clearFault();
  b->run(0.2f);
  TEST_ASSERT_TRUE(b->ch.fault() == Fault::None);
  TEST_ASSERT_EQUAL_UINT32(1, b->ch.restarts());  // Clear_Errors wasn't a second one
}

void test_an_axis_error_that_clears_without_clear_errors_is_a_restart() {
  // A quick reboot (under the heartbeat timeout) shows as the error going away
  // without our Clear_Errors.
  auto b = soloBench<FlakyBus>();
  TEST_ASSERT_TRUE(b->ch.setZero(1.0f) == Result::Ok);
  b->drive.injectAxisError(cs::axis_error::kEncoderFailed);
  b->run(0.3f);
  TEST_ASSERT_TRUE(b->ch.fault() == Fault::Driver);
  TEST_ASSERT_TRUE(b->ch.homed());  // an error alone keeps the zero
  TEST_ASSERT_EQUAL_UINT32(0, b->ch.restarts());
  TEST_ASSERT_TRUE(b->sim.send(cs::clearErrors(kNode)));  // not from the channel
  b->run(0.3f);
  TEST_ASSERT_EQUAL_UINT32(1, b->ch.restarts());
  TEST_ASSERT_FALSE(b->ch.homed());
}

void test_an_esp32_that_dies_mid_stream_leaves_the_drive_holding() {
  // The reviewer's probe: the ESP32 stops (a crash; unplugging USB powers it
  // down) while streaming. The last Set_Input_Pos is a position: the drive
  // holds near it rather than running on (the ODrive's own watchdog, required
  // in docs/boards/esp32-can-odrive.md, then IDLEs it; not modelled here).
  auto b = soloBench<FlakyBus>();
  TEST_ASSERT_TRUE(b->ch.configure(fast(), nullptr, StopMode::Decel) == Result::Ok);
  TEST_ASSERT_TRUE(b->ch.enable() == Result::Ok);
  b->run(0.05f);
  TEST_ASSERT_TRUE(b->ch.setVelocity(6.0) == Result::Ok);
  b->run(0.3f);
  const float p0 = b->drive.position() * kTwoPiF;
  for (int i = 0; i < 2000; ++i) b->sim.advance(kDt);  // no ch.update(): the ESP32 is gone
  char msg[120];
  snprintf(msg, sizeof(msg), "2 s after the ESP32 stopped: vel %.3f rad/s, moved %.3f rad",
           b->drive.velocity() * kTwoPiF, b->drive.position() * kTwoPiF - p0);
  TEST_MESSAGE(msg);
  TEST_ASSERT_TRUE_MESSAGE(std::fabs(b->drive.velocity()) < 0.01f, "still spinning");
  TEST_ASSERT_TRUE(std::fabs(b->drive.position() * kTwoPiF - p0) < 0.5f);
}

void test_a_partial_set_gains_never_sends_a_gain_the_drive_wasnt_given() {
  // gains_known false (the default: the drive keeps its own saved gains): a
  // gain the host never named is not known, so no frame carries a placeholder
  // for it.
  auto b = soloBench<FlakyBus>();
  uint32_t from = b->sim.logSize();
  const GainSetting vel_only[] = {{"vel_gain", 0.2}};  // Set_Vel_Gains needs both
  TEST_ASSERT_TRUE(b->ch.setGains(vel_only, 1) == Result::Invalid);
  TEST_ASSERT_EQUAL_STRING(
      "vel_gain and vel_integrator_gain go in one CAN frame: give both, or set gains_known",
      b->ch.refusal());
  std::vector<CanFrame> f = sent(b->sim, from);
  TEST_ASSERT_EQUAL_INT(0, count(f, kNode, cs::Cmd::SetVelGains));
  TEST_ASSERT_EQUAL_INT(0, count(f, kNode, cs::Cmd::SetPosGain));

  from = b->sim.logSize();
  const GainSetting pos_only[] = {{"pos_gain", 25.0}};
  TEST_ASSERT_TRUE(b->ch.setGains(pos_only, 1) == Result::Ok);
  f = sent(b->sim, from);
  TEST_ASSERT_EQUAL_INT(1, count(f, kNode, cs::Cmd::SetPosGain));
  TEST_ASSERT_EQUAL_INT(0, count(f, kNode, cs::Cmd::SetVelGains));
  b->run(0.05f);
  TEST_ASSERT_EQUAL_FLOAT(25.0f, b->drive.config().pos_gain);
  const float drive_vel_gain = b->drive.config().vel_gain;

  from = b->sim.logSize();
  const GainSetting both[] = {{"vel_gain", 0.2}, {"vel_integrator_gain", 0.4}};
  TEST_ASSERT_TRUE(b->ch.setGains(both, 2) == Result::Ok);
  f = sent(b->sim, from);
  TEST_ASSERT_EQUAL_INT(1, count(f, kNode, cs::Cmd::SetVelGains));
  TEST_ASSERT_TRUE(drive_vel_gain != 0.2f);

  from = b->sim.logSize();  // now all three are known: one name is enough
  const GainSetting one[] = {{"vel_gain", 0.3}};
  TEST_ASSERT_TRUE(b->ch.setGains(one, 1) == Result::Ok);
  f = sent(b->sim, from);
  cs::VelGains vg;
  TEST_ASSERT_TRUE(cs::decode(f[find(f, kNode, cs::Cmd::SetVelGains)], &vg));
  TEST_ASSERT_EQUAL_FLOAT(0.3f, vg.vel_gain);
  TEST_ASSERT_EQUAL_FLOAT(0.4f, vg.vel_integrator_gain);
  b->run(0.05f);
  TEST_ASSERT_EQUAL_FLOAT(25.0f, b->drive.config().pos_gain);
  TEST_ASSERT_EQUAL_FLOAT(0.3f, b->drive.config().vel_gain);
  TEST_ASSERT_EQUAL_FLOAT(0.4f, b->drive.config().vel_integrator_gain);
}

// ---- the MCP2515 (bounded, reordering transmit buffers) --------------------------------

void test_the_sim_bus_models_three_buffers_sent_highest_first() {
  // Why Mcp2515CanBus queues in software: three frames in the three buffers
  // reach the bus last-first, and a fourth is refused.
  SimCanBus sim;
  SimODrive drive{sim, kNode};
  sim.setTxModel(mcp2515());
  TEST_ASSERT_TRUE(sim.begin());
  TEST_ASSERT_TRUE(sim.send(cs::setInputVel(kNode, cs::InputVel{0.0f, 0.0f})));
  TEST_ASSERT_TRUE(sim.send(cs::setInputPos(kNode, cs::InputPos{0.0f, 0.0f, 0.0f})));
  TEST_ASSERT_TRUE(sim.send(cs::setControllerMode(kNode, cs::ControlMode::PositionControl,
                                                  cs::InputMode::Passthrough)));
  TEST_ASSERT_FALSE(sim.send(cs::setAxisState(kNode, cs::AxisState::ClosedLoopControl)));
  TEST_ASSERT_EQUAL_UINT8(3, sim.txBusy());
  sim.clearLog();
  sim.advance(kDt);  // two frames fit in 1 ms
  TEST_ASSERT_EQUAL_UINT8(1, sim.txBusy());
  sim.advance(kDt);
  TEST_ASSERT_EQUAL_UINT8(0, sim.txBusy());
  const std::vector<CanFrame> f = sent(sim);
  TEST_ASSERT_EQUAL_UINT32(3, static_cast<uint32_t>(f.size()));
  TEST_ASSERT_TRUE(cs::is(f[0], kNode, cs::Cmd::SetControllerMode));
  TEST_ASSERT_TRUE(cs::is(f[1], kNode, cs::Cmd::SetInputPos));
  TEST_ASSERT_TRUE(cs::is(f[2], kNode, cs::Cmd::SetInputVel));
}

void test_the_tx_fifo_keeps_order_and_refuses_when_full() {
  CanTxFifo fifo;
  CanFrame f;
  for (uint8_t i = 0; i < CanTxFifo::kCapacity; ++i) {
    f.id = i;
    TEST_ASSERT_TRUE(fifo.push(f));
  }
  f.id = 99;
  TEST_ASSERT_FALSE(fifo.push(f));
  for (uint8_t i = 0; i < CanTxFifo::kCapacity; ++i) {
    TEST_ASSERT_EQUAL_UINT32(i, fifo.front()->id);
    fifo.pop();
    f.id = 100 + i;  // wrap around while draining
    if (i < 4) TEST_ASSERT_TRUE(fifo.push(f));
  }
  TEST_ASSERT_EQUAL_UINT8(4, fifo.size());
  TEST_ASSERT_EQUAL_UINT32(100, fifo.front()->id);
  fifo.clear();
  TEST_ASSERT_TRUE(fifo.empty());
  TEST_ASSERT_TRUE(fifo.front() == nullptr);
}

void test_on_an_mcp2515_frames_go_out_in_order_and_a_move_completes() {
  // The reviewer's probe on the back end as built: the ordered queue feeding
  // one buffer of a three-buffer, highest-first controller.
  auto b = soloBench<Mcp2515Like>(mcp2515());
  TEST_ASSERT_TRUE(b->ch.configure(fast(), nullptr, StopMode::Decel) == Result::Ok);
  while (b->sim.txBusy() > 0 || !b->can.fifo.empty()) {  // drain, so the logs line up
    b->sim.advance(kDt);
    b->can.pump();
  }
  b->can.sent.clear();
  const uint32_t from = b->sim.logSize();
  TEST_ASSERT_TRUE(b->ch.enable() == Result::Ok);
  b->run(0.6f);
  TEST_ASSERT_TRUE(b->ch.fault() == Fault::None);
  TEST_ASSERT_TRUE(b->drive.state() == cs::AxisState::ClosedLoopControl);
  TEST_ASSERT_TRUE(b->ch.setPosition(5.0, INFINITY) == Result::Ok);
  b->run(2.0f);
  char msg[120];
  snprintf(msg, sizeof(msg), "pos %.4f rad, %d sends refused, %u queued at the end",
           b->ch.position(), b->can.refused, static_cast<unsigned>(b->can.fifo.size()));
  TEST_MESSAGE(msg);
  TEST_ASSERT_TRUE(b->ch.fault() == Fault::None);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 5.0f, b->ch.position());
  TEST_ASSERT_EQUAL_INT(0, b->can.refused);
  // On the wire in exactly the order send() took them.
  const std::vector<CanFrame> wire = sent(b->sim, from);
  TEST_ASSERT_TRUE(wire.size() + b->can.fifo.size() + b->sim.txBusy() == b->can.sent.size());
  for (size_t i = 0; i < wire.size(); ++i) {
    TEST_ASSERT_EQUAL_HEX32(b->can.sent[i].id, wire[i].id);
    TEST_ASSERT_EQUAL_MEMORY(b->can.sent[i].data, wire[i].data, 8);
  }
}

// ---- round 2: ENABLE for a silent drive, the current limit (PR #94) ------------------

/// The reviewer's round-2 probe: ENABLE `delay_ms` after the ODrive lost its
/// supply, on the MCP2515 back end with nothing acknowledging (the
/// controller holds its frame, the queue waits). DRIVER latches; then the
/// drive is powered up with a new count. No CLOSED_LOOP may reach it.
void enableWhileUnpoweredThenPowerUp(int delay_ms, Result expected) {
  auto b = soloBench<Mcp2515Like>(mcp2515());
  TEST_ASSERT_TRUE(b->ch.configure(fast(), nullptr, StopMode::Decel) == Result::Ok);
  TEST_ASSERT_TRUE(b->ch.setZero(0.0f) == Result::Ok);
  b->drive.setPosition(3.0f);
  b->run(0.2f);
  b->drive.setOnline(false);  // supply off
  b->sim.setTxHeld(true);     // nobody acknowledges
  b->run(delay_ms * 1e-3f);
  const Result r = b->ch.enable();
  b->run(0.8f);
  char msg[200];
  snprintf(msg, sizeof(msg), "ENABLE %d ms after the cut -> %d; then fault %d, %u queued, %u held",
           delay_ms, static_cast<int>(r), static_cast<int>(b->ch.fault()),
           static_cast<unsigned>(b->can.fifo.size()), static_cast<unsigned>(b->sim.txBusy()));
  TEST_MESSAGE(msg);
  TEST_ASSERT_TRUE(r == expected);
  TEST_ASSERT_TRUE(b->ch.fault() == Fault::Driver);
  b->drive.setPosition(0.4f);  // boots, its count started over
  b->drive.setOnline(true);
  b->sim.setTxHeld(false);
  int closed_ms = 0;
  float moved = 0.0f;
  const float p0 = b->drive.position();
  for (int i = 0; i < 500; ++i) {
    b->tick();
    if (b->drive.state() == cs::AxisState::ClosedLoopControl) ++closed_ms;
    moved = std::fmax(moved, std::fabs(b->drive.position() - p0) * kTwoPiF);
  }
  snprintf(msg, sizeof(msg), "after power-up: %d ms in CLOSED_LOOP, %.4f rad of motion", closed_ms,
           moved);
  TEST_MESSAGE(msg);
  TEST_ASSERT_EQUAL_INT_MESSAGE(0, closed_ms, "a stale CLOSED_LOOP reached a freshly powered drive");
  TEST_ASSERT_TRUE(moved < 1e-3f);
  TEST_ASSERT_EQUAL_INT(0, static_cast<int>(b->drive.received(cs::Cmd::SetControllerMode)));
}

void test_enable_50_ms_after_the_drive_lost_power_never_reaches_it_at_power_up() {
  // The heartbeat is still fresh: ENABLE is taken and its frames are held.
  // DRIVER drops them (the queue and the controller's buffer) before IDLE.
  enableWhileUnpoweredThenPowerUp(50, Result::Ok);
}

void test_enable_600_ms_after_the_drive_lost_power_is_refused_with_driver() {
  enableWhileUnpoweredThenPowerUp(600, Result::Faulted);
}

void test_a_drive_that_loses_power_mid_move_gets_no_stale_frames_at_power_up() {
  auto b = soloBench<Mcp2515Like>(mcp2515());
  TEST_ASSERT_TRUE(b->ch.configure(fast(), nullptr, StopMode::Decel) == Result::Ok);
  TEST_ASSERT_TRUE(b->ch.enable() == Result::Ok);
  b->run(0.1f);
  TEST_ASSERT_TRUE(b->ch.setVelocity(4.0) == Result::Ok);
  b->run(0.3f);
  b->drive.setOnline(false);
  b->sim.setTxHeld(true);
  b->run(0.8f);
  // FOLLOWING_ERROR first (the estimates stopped while the setpoint ran on),
  // or DRIVER: either disables, dropping the held frames before IDLE.
  TEST_ASSERT_TRUE(b->ch.fault() != Fault::None);
  TEST_ASSERT_FALSE(b->ch.state().enabled);
  const uint32_t before = b->drive.received(cs::Cmd::SetInputPos);
  b->drive.setPosition(0.0f);
  b->drive.setOnline(true);
  b->sim.setTxHeld(false);
  int closed_ms = 0;
  for (int i = 0; i < 300; ++i) {
    b->tick();
    if (b->drive.state() == cs::AxisState::ClosedLoopControl) ++closed_ms;
  }
  TEST_ASSERT_EQUAL_INT(0, closed_ms);
  TEST_ASSERT_EQUAL_UINT32(before, b->drive.received(cs::Cmd::SetInputPos));  // none stale
  TEST_ASSERT_TRUE(b->drive.state() == cs::AxisState::Idle);
}

void test_enable_is_refused_until_the_current_limit_is_set() {
  // Config's current_limit 0 means "not set": Set_Limits would write it over
  // the drive's own (SAFETY.md §3), so ENABLE is refused and nothing is sent.
  SimCanBus sim;
  ODriveBus odrives{sim};
  SimODrive drive{sim, kNode};
  ODriveChannel ch{odrives, kNode};  // the default Config
  TEST_ASSERT_TRUE(ch.begin());
  for (int i = 0; i < 300; ++i) {
    sim.advance(kDt);
    ch.update(kDt);
  }
  const uint32_t from = sim.logSize();
  TEST_ASSERT_TRUE(ch.enable() == Result::Config);
  TEST_ASSERT_FALSE(ch.state().enabled);
  TEST_ASSERT_TRUE(ch.fault() == Fault::None);
  TEST_ASSERT_EQUAL_STRING(
      "current limit not set: set kCurrentLimitA in board_config.h (at most odrivetool's)",
      ch.refusal());
  const std::vector<CanFrame> f = sent(sim, from);
  TEST_ASSERT_EQUAL_INT(0, count(f, kNode, cs::Cmd::SetLimits));
  TEST_ASSERT_EQUAL_INT(0, count(f, kNode, cs::Cmd::SetAxisState));
}

void test_enable_of_a_silent_drive_is_nacked_driver_over_the_protocol() {
  auto d = deviceBench(0);
  d->send("HELLO", ",\"host\":\"test\",\"protocols\":[0]");
  d->drive0.setOnline(false);
  d->run(700);
  d->send("ENABLE");
  d->run(5);
  TEST_ASSERT_TRUE(d->lines("\"code\":\"DRIVER\"") >= 1);  // the NACK (and the FAULT event)
  TEST_ASSERT_EQUAL_INT(
      1, d->lines("channel 0: the ODrive (node 2) isn't answering: no heartbeat for 500 ms"));
  const size_t at = d->link.out.find("isn't answering");
  const size_t start = d->link.out.rfind('\n', at) + 1;  // npos + 1 == 0 on the first line
  const std::string line = d->link.out.substr(start, d->link.out.find('\n', at) - start);
  TEST_ASSERT_TRUE(line.find("\"NACK\"") != std::string::npos);
  TEST_ASSERT_TRUE(line.find("\"code\":\"DRIVER\"") != std::string::npos);
  TEST_ASSERT_FALSE(d->ch0.state().enabled);
  TEST_ASSERT_FALSE(d->ch1.state().enabled);  // all or nothing
}

void test_a_partial_set_gains_is_nacked_with_the_reason() {
  ODriveChannel::Config config = channelConfig();
  config.gains_known = false;  // the default: the drive's gains aren't known
  auto d = deviceBench(0, config);
  d->send("HELLO", ",\"host\":\"test\",\"protocols\":[0]");
  d->send("SET_GAINS", ",\"ch\":0,\"gains\":{\"vel_gain\":0.2}");
  d->run(5);
  TEST_ASSERT_EQUAL_INT(
      1, d->lines("channel 0: vel_gain and vel_integrator_gain go in one CAN frame: give both, or "
                  "set gains_known"));
}

/// Two drives behind the MCP2515 back end (ordered queue, one buffer).
struct TwoOnMcp {
  SimCanBus sim;
  Mcp2515Like can{sim};
  ODriveBus odrives{can};
  SimODrive drive0{sim, kNode, driveConfig(), drivePlant()};
  SimODrive drive1{sim, kNode + 1, driveConfig(), drivePlant()};
  ODriveChannel ch0{odrives, kNode, channelConfig()};
  ODriveChannel ch1{odrives, kNode + 1, channelConfig()};
  TwoOnMcp() {
    sim.setTxModel(mcp2515());
    TEST_ASSERT_TRUE(ch0.begin());
    TEST_ASSERT_TRUE(ch1.begin());
    for (int i = 0; i < 300; ++i) tick();
  }
  void tick() {
    sim.advance(kDt);
    ch0.update(kDt);
    ch1.update(kDt);
  }
};

void test_two_moving_axes_on_an_mcp2515_drain_the_queue() {
  std::unique_ptr<TwoOnMcp> b(new TwoOnMcp());
  TEST_ASSERT_TRUE(b->ch0.configure(fast(), nullptr, StopMode::Decel) == Result::Ok);
  TEST_ASSERT_TRUE(b->ch1.configure(fast(), nullptr, StopMode::Decel) == Result::Ok);
  TEST_ASSERT_TRUE(b->ch0.enable() == Result::Ok);
  TEST_ASSERT_TRUE(b->ch1.enable() == Result::Ok);
  for (int i = 0; i < 100; ++i) b->tick();
  TEST_ASSERT_TRUE(b->ch0.setVelocity(6.0) == Result::Ok);
  TEST_ASSERT_TRUE(b->ch1.setVelocity(-6.0) == Result::Ok);
  const size_t sent0 = b->can.sent.size();
  uint8_t worst = 0;
  for (int i = 0; i < 1500; ++i) {
    b->tick();
    if (b->can.fifo.size() > worst) worst = b->can.fifo.size();
  }
  char msg[160];
  snprintf(msg, sizeof(msg),
           "2 axes moving on an MCP2515: %u frames in 1.5 s, at most %u queued, %d refused, vel "
           "%.3f / %.3f rad/s",
           static_cast<unsigned>(b->can.sent.size() - sent0), static_cast<unsigned>(worst),
           b->can.refused, b->ch0.velocity(), b->ch1.velocity());
  TEST_MESSAGE(msg);
  TEST_ASSERT_EQUAL_INT(0, b->can.refused);
  TEST_ASSERT_TRUE(worst <= 4);
  TEST_ASSERT_TRUE(b->ch0.fault() == Fault::None && b->ch1.fault() == Fault::None);
  TEST_ASSERT_FLOAT_WITHIN(0.3f, 6.0f, b->ch0.velocity());
  TEST_ASSERT_FLOAT_WITHIN(0.3f, -6.0f, b->ch1.velocity());
}

// ---- round 3 (PR #94) ---------------------------------------------------------------

void test_stop_disable_on_a_one_axis_mcp2515_is_idle_at_the_drive_by_the_next_tick() {
  // The owner's bench: every frame is node 2's, so the one in TXB0 is
  // aborted (a register write, no reset) and IDLE takes its place at once.
  auto b = soloBench<Mcp2515Like>(mcp2515());
  TEST_ASSERT_TRUE(b->ch.configure(fast(), nullptr, StopMode::Decel) == Result::Ok);
  int worst_ms = -1;
  for (int k = 0; k < 20; ++k) {
    TEST_ASSERT_TRUE(b->ch.enable() == Result::Ok);
    TEST_ASSERT_TRUE(b->ch.setVelocity(6.0) == Result::Ok);
    for (int i = 0; i < 53 + k; ++i) b->tick();  // STOPs at different points of the stream
    b->ch.stop(StopMode::Disable);
    int ms = 0;
    while (b->drive.state() != cs::AxisState::Idle && ms < 50) {
      b->tick();
      ++ms;
    }
    if (ms > worst_ms) worst_ms = ms;
  }
  char msg[100];
  snprintf(msg, sizeof(msg), "one axis, 20 STOP disables: IDLE at the drive after at most %d tick(s)",
           worst_ms);
  TEST_MESSAGE(msg);
  TEST_ASSERT_TRUE(worst_ms <= 1);
  TEST_ASSERT_TRUE(b->ch.fault() == Fault::None);
}

void test_stop_disable_while_moving_on_an_mcp2515_is_idle_within_two_ticks() {
  // With a second axis on the bus its frame may hold TXB0 (not aborted:
  // it isn't ours): IDLE, first in the queue, follows it about 0.5 ms later,
  // loaded at the next pump. The other axis loses nothing.
  std::unique_ptr<TwoOnMcp> b(new TwoOnMcp());
  TEST_ASSERT_TRUE(b->ch0.configure(fast(), nullptr, StopMode::Decel) == Result::Ok);
  TEST_ASSERT_TRUE(b->ch1.configure(fast(), nullptr, StopMode::Decel) == Result::Ok);
  TEST_ASSERT_TRUE(b->ch0.enable() == Result::Ok);
  TEST_ASSERT_TRUE(b->ch1.enable() == Result::Ok);
  for (int i = 0; i < 100; ++i) b->tick();
  TEST_ASSERT_TRUE(b->ch0.setVelocity(6.0) == Result::Ok);
  TEST_ASSERT_TRUE(b->ch1.setVelocity(-6.0) == Result::Ok);
  int worst_ms = -1;
  for (int k = 0; k < 20; ++k) {  // STOPs at different points of the stream
    for (int i = 0; i < 37; ++i) b->tick();
    b->ch0.stop(StopMode::Disable);
    int ms = 0;
    while (b->drive0.state() != cs::AxisState::Idle && ms < 50) {
      b->tick();
      ++ms;
    }
    if (ms > worst_ms) worst_ms = ms;
    TEST_ASSERT_TRUE(b->ch0.fault() == Fault::None);
    TEST_ASSERT_TRUE(b->ch0.enable() == Result::Ok);
    TEST_ASSERT_TRUE(b->ch0.setVelocity(6.0) == Result::Ok);
  }
  char msg[120];
  snprintf(msg, sizeof(msg), "20 STOP disables while moving: IDLE at the drive after at most %d tick(s)",
           worst_ms);
  TEST_MESSAGE(msg);
  TEST_ASSERT_TRUE(worst_ms <= 2);
  TEST_ASSERT_TRUE(b->ch1.fault() == Fault::None);  // the other axis streamed on
  TEST_ASSERT_FLOAT_WITHIN(0.3f, -6.0f, b->ch1.velocity());
}

void test_a_drive_error_that_persists_after_clear_fault_is_reported_as_driver() {
  // The reviewer's probe: CLEAR_FAULT, but the error comes straight back.
  // After two heartbeats ENABLE says DRIVER with the error, not "again in 0.1 s".
  auto b = soloBench<FlakyBus>();
  b->drive.injectAxisError(cs::axis_error::kEncoderFailed);
  b->run(0.3f);
  TEST_ASSERT_TRUE(b->ch.fault() == Fault::Driver);
  b->ch.clearFault();
  b->run(0.002f);  // Clear_Errors reaches the drive...
  b->drive.injectAxisError(cs::axis_error::kEncoderFailed);  // ...the fault is still there
  b->run(0.5f);
  TEST_ASSERT_TRUE(b->ch.checkEnable() == Result::Faulted);
  TEST_ASSERT_TRUE(b->ch.fault() == Fault::Driver);
  TEST_ASSERT_NOT_NULL(b->ch.refusal());
  TEST_ASSERT_NOT_NULL(strstr(b->ch.refusal(), "reports axis error"));
  TEST_ASSERT_EQUAL_UINT32(0, b->ch.restarts());
}

void test_a_clear_errors_dropped_by_a_disable_is_sent_again() {
  auto b = soloBench<Mcp2515Like>(mcp2515());
  b->drive.injectAxisError(cs::axis_error::kEncoderFailed);
  b->run(0.3f);
  TEST_ASSERT_TRUE(b->ch.fault() == Fault::Driver);
  TEST_ASSERT_TRUE(b->ch.setZero(0.0f) == Result::Ok);
  const uint32_t clears = b->drive.received(cs::Cmd::ClearErrors);
  b->ch.clearFault();               // Clear_Errors into the controller...
  b->ch.stop(StopMode::Disable);    // ...and dropped by the disable, before the wire
  b->run(0.5f);
  TEST_ASSERT_EQUAL_UINT32(clears + 1, b->drive.received(cs::Cmd::ClearErrors));
  TEST_ASSERT_EQUAL_UINT32(0, b->drive.axisError());
  TEST_ASSERT_TRUE(b->ch.fault() == Fault::None);
  TEST_ASSERT_EQUAL_UINT32(0, b->ch.restarts());  // not mistaken for a reboot
  TEST_ASSERT_TRUE(b->ch.homed());
}

void test_drop_pending_never_matches_an_extended_id() {
  CanTxFifo fifo;
  CanFrame f;
  f.id = (2u << 5) | 0x07;
  TEST_ASSERT_TRUE(fifo.push(f));
  f.extended = true;  // the same low bits, but a 29-bit id
  TEST_ASSERT_TRUE(fifo.push(f));
  TEST_ASSERT_EQUAL_UINT8(1, fifo.removeMatching(0x1FFFFFE0u, 2u << 5));
  TEST_ASSERT_EQUAL_UINT8(1, fifo.size());
  TEST_ASSERT_TRUE(fifo.front()->extended);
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
  RUN_TEST(test_can_load_streaming_2_axes_with_100_hz_telemetry_is_under_40_percent);
  RUN_TEST(test_can_load_with_the_odrives_own_10_ms_estimates_is_under_40_percent);
  RUN_TEST(test_after_enable_no_controller_mode_is_ever_sent);
  RUN_TEST(test_a_refused_input_pos_at_the_end_of_a_move_never_reverses_the_motor);
  RUN_TEST(test_enable_resumes_from_the_first_frame_not_queued);
  RUN_TEST(test_an_odrive_restart_latches_driver_and_clears_homed_and_the_offset);
  RUN_TEST(test_an_axis_error_that_clears_without_clear_errors_is_a_restart);
  RUN_TEST(test_an_esp32_that_dies_mid_stream_leaves_the_drive_holding);
  RUN_TEST(test_a_partial_set_gains_never_sends_a_gain_the_drive_wasnt_given);
  RUN_TEST(test_the_sim_bus_models_three_buffers_sent_highest_first);
  RUN_TEST(test_the_tx_fifo_keeps_order_and_refuses_when_full);
  RUN_TEST(test_on_an_mcp2515_frames_go_out_in_order_and_a_move_completes);
  RUN_TEST(test_enable_50_ms_after_the_drive_lost_power_never_reaches_it_at_power_up);
  RUN_TEST(test_enable_600_ms_after_the_drive_lost_power_is_refused_with_driver);
  RUN_TEST(test_a_drive_that_loses_power_mid_move_gets_no_stale_frames_at_power_up);
  RUN_TEST(test_enable_is_refused_until_the_current_limit_is_set);
  RUN_TEST(test_enable_of_a_silent_drive_is_nacked_driver_over_the_protocol);
  RUN_TEST(test_a_partial_set_gains_is_nacked_with_the_reason);
  RUN_TEST(test_two_moving_axes_on_an_mcp2515_drain_the_queue);
  RUN_TEST(test_stop_disable_on_a_one_axis_mcp2515_is_idle_at_the_drive_by_the_next_tick);
  RUN_TEST(test_stop_disable_while_moving_on_an_mcp2515_is_idle_within_two_ticks);
  RUN_TEST(test_a_drive_error_that_persists_after_clear_fault_is_reported_as_driver);
  RUN_TEST(test_a_clear_errors_dropped_by_a_disable_is_sent_again);
  RUN_TEST(test_drop_pending_never_matches_an_extended_id);
  return UNITY_END();
}
