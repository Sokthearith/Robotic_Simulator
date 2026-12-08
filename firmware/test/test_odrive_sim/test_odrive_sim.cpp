// CANSimple codec, SimCanBus and SimODrive (PLAN-phase-5.md, Step 4, P5-T10).
//
// The frame examples come from the ODrive 0.5 CAN protocol documentation (the
// id rule and its example: "an Axis ID of 0x01 with a command of 0x0C would
// result in 0x2C"; the message table's layouts) and from what
// legacy/v6/firmware/DCLabRobot/src/DCLabODrive.cpp sends to the owner's MKS
// ODrive Mini on node 2 (read, not edited). The bytes are written out by hand
// here, not produced by the code under test.
#include <unity.h>

#include <cmath>
#include <cstring>
#include <initializer_list>
#include <memory>

#include "odrive/CanSimple.h"
#include "sim/SimCanBus.h"
#include "sim/SimODrive.h"

using namespace robosim;
namespace cs = robosim::cansimple;

namespace {

constexpr uint8_t kNode = 2;  // the owner's bench
constexpr float kDt = 0.001f;

void assertFrame(const CanFrame& f, uint32_t id, std::initializer_list<uint8_t> bytes,
                 bool rtr = false) {
  TEST_ASSERT_EQUAL_HEX32(id, f.id);
  TEST_ASSERT_FALSE(f.extended);
  TEST_ASSERT_EQUAL(rtr, f.rtr);
  TEST_ASSERT_EQUAL_UINT8(bytes.size(), f.len);
  uint8_t i = 0;
  for (uint8_t b : bytes) {
    TEST_ASSERT_EQUAL_HEX8_MESSAGE(b, f.data[i], "data byte");
    ++i;
  }
}

CanFrame raw(uint32_t id, std::initializer_list<uint8_t> bytes) {
  CanFrame f;
  f.id = id;
  f.len = static_cast<uint8_t>(bytes.size());
  uint8_t i = 0;
  for (uint8_t b : bytes) {
    f.data[i++] = b;
  }
  return f;
}

/// A host on the bus that remembers what it received.
struct Bench {
  SimCanBus bus;
  SimODrive odrive{bus, kNode};
  CanFrame inbox[1024];
  int received = 0;

  Bench() { bus.begin(); }

  void run(float seconds) {
    const int n = static_cast<int>(std::lround(seconds / kDt));
    for (int i = 0; i < n; ++i) {
      bus.advance(kDt);
      CanFrame f;
      while (bus.receive(&f)) {
        if (received < 1024) {
          inbox[received] = f;
        }
        ++received;
      }
    }
  }
  int count(cs::Cmd cmd, int from = 0) const {
    int n = 0;
    for (int i = from; i < received && i < 1024; ++i) {
      n += cs::is(inbox[i], kNode, cmd) ? 1 : 0;
    }
    return n;
  }
  const CanFrame* last(cs::Cmd cmd) const {
    for (int i = (received < 1024 ? received : 1024) - 1; i >= 0; --i) {
      if (cs::is(inbox[i], kNode, cmd)) {
        return &inbox[i];
      }
    }
    return nullptr;
  }
  /// DCLabRobot's enable: hold velocity 0, velocity mode with ramp, closed loop.
  void enable() {
    bus.send(cs::setInputVel(kNode, cs::InputVel{0.0f, 0.0f}));
    bus.send(cs::setControllerMode(kNode, cs::ControlMode::VelocityControl, cs::InputMode::VelRamp));
    bus.send(cs::setAxisState(kNode, cs::AxisState::ClosedLoopControl));
    run(0.002f);
  }
  /// DCLabRobot's setPosition from velocity mode: input_pos = here, then trap traj.
  void positionMode() {
    bus.send(cs::setInputPos(kNode, cs::InputPos{odrive.position(), 0.0f, 0.0f}));
    bus.send(cs::setControllerMode(kNode, cs::ControlMode::PositionControl, cs::InputMode::TrapTraj));
    run(0.002f);
  }
};

std::unique_ptr<Bench> bench() { return std::make_unique<Bench>(); }

}  // namespace

void setUp() {}
void tearDown() {}

// ---- ids ---------------------------------------------------------------------------

void test_the_id_is_node_shifted_5_or_cmd() {
  TEST_ASSERT_EQUAL_HEX32(0x2C, cs::frameId(1, cs::Cmd::SetInputPos));  // the ODrive doc's example
  TEST_ASSERT_EQUAL_HEX32(0x41, cs::frameId(kNode, cs::Cmd::Heartbeat));
  TEST_ASSERT_EQUAL_HEX32(0x7FB, cs::frameId(63, cs::Cmd::SetVelGains));
  for (uint8_t node = 0; node <= cs::kMaxNodeId; ++node) {
    const uint32_t id = cs::frameId(node, cs::Cmd::GetIq);
    TEST_ASSERT_TRUE(id <= 0x7FF);
    TEST_ASSERT_EQUAL_UINT8(node, cs::nodeOf(id));
    TEST_ASSERT_EQUAL_UINT8(0x14, cs::cmdOf(id));
  }
  CanFrame ext = cs::heartbeat(kNode, cs::Heartbeat{});
  ext.extended = true;
  TEST_ASSERT_FALSE(cs::is(ext, kNode, cs::Cmd::Heartbeat));
}

// ---- encoders: node 2, the bytes DCLabRobot sends --------------------------------

void test_set_axis_state_and_controller_mode_frames() {
  assertFrame(cs::setAxisState(kNode, cs::AxisState::ClosedLoopControl), 0x47, {0x08, 0, 0, 0});
  assertFrame(cs::setAxisState(kNode, cs::AxisState::Idle), 0x47, {0x01, 0, 0, 0});
  assertFrame(cs::setControllerMode(kNode, cs::ControlMode::PositionControl, cs::InputMode::TrapTraj),
              0x4B, {0x03, 0, 0, 0, 0x05, 0, 0, 0});
  assertFrame(cs::setControllerMode(kNode, cs::ControlMode::VelocityControl, cs::InputMode::VelRamp),
              0x4B, {0x02, 0, 0, 0, 0x02, 0, 0, 0});
  assertFrame(cs::clearErrors(kNode), 0x58, {});
}

void test_input_frames() {
  assertFrame(cs::setInputPos(kNode, cs::InputPos{1.0f, 0.0f, 0.0f}), 0x4C,
              {0x00, 0x00, 0x80, 0x3F, 0, 0, 0, 0});
  // vel_ff 1.5 turns/s → 1500 = 0x05DC; torque_ff -0.25 Nm → -250 = 0xFF06.
  assertFrame(cs::setInputPos(kNode, cs::InputPos{-0.5f, 1.5f, -0.25f}), 0x4C,
              {0x00, 0x00, 0x00, 0xBF, 0xDC, 0x05, 0x06, 0xFF});
  // Saturated to the int16 range; not-a-number sends 0.
  const CanFrame sat = cs::setInputPos(kNode, cs::InputPos{0.0f, 40.0f, NAN});
  TEST_ASSERT_EQUAL_INT16(32767, cs::getI16(sat.data + 4));
  TEST_ASSERT_EQUAL_INT16(0, cs::getI16(sat.data + 6));
  assertFrame(cs::setInputVel(kNode, cs::InputVel{-2.0f, 0.0f}), 0x4D,
              {0x00, 0x00, 0x00, 0xC0, 0, 0, 0, 0});
}

void test_gain_frames() {
  assertFrame(cs::setPosGain(kNode, 20.0f), 0x5A, {0x00, 0x00, 0xA0, 0x41});
  assertFrame(cs::setVelGains(kNode, cs::VelGains{0.5f, 1.0f}), 0x5B,
              {0x00, 0x00, 0x00, 0x3F, 0x00, 0x00, 0x80, 0x3F});
}

void test_requests_are_remote_frames_of_length_8() {
  assertFrame(cs::request(kNode, cs::Cmd::GetEncoderEstimates), 0x49, {0, 0, 0, 0, 0, 0, 0, 0}, true);
  TEST_ASSERT_EQUAL_HEX32(0x54, cs::request(kNode, cs::Cmd::GetIq).id);
  TEST_ASSERT_EQUAL_HEX32(0x57, cs::request(kNode, cs::Cmd::GetVbusVoltage).id);
}

// ---- decoders -------------------------------------------------------------------------

void test_decode_heartbeat() {
  cs::Heartbeat hb;
  // Closed loop, no error, trajectory done (0.5.4+ byte 7 bit 7).
  TEST_ASSERT_TRUE(cs::decode(raw(0x41, {0, 0, 0, 0, 0x08, 0, 0, 0x80}), &hb));
  TEST_ASSERT_EQUAL_HEX32(0, hb.axis_error);
  TEST_ASSERT_EQUAL(cs::AxisState::ClosedLoopControl, hb.state);
  TEST_ASSERT_TRUE(hb.traj_done);
  TEST_ASSERT_FALSE(hb.motor_error);
  // MOTOR_FAILED, idle, motor flag set.
  TEST_ASSERT_TRUE(cs::decode(raw(0x41, {0x40, 0, 0, 0, 0x01, 0x01, 0, 0}), &hb));
  TEST_ASSERT_EQUAL_HEX32(cs::axis_error::kMotorFailed, hb.axis_error);
  TEST_ASSERT_EQUAL(cs::AxisState::Idle, hb.state);
  TEST_ASSERT_TRUE(hb.motor_error);
  TEST_ASSERT_FALSE(hb.traj_done);
  // 0.5.1-style 5-byte heartbeat (all DCLabRobot needs): flags read as false.
  TEST_ASSERT_TRUE(cs::decode(raw(0x41, {0x00, 0x08, 0, 0, 0x08}), &hb));
  TEST_ASSERT_EQUAL_HEX32(0x800, hb.axis_error);
  TEST_ASSERT_FALSE(hb.traj_done);
  // Too short, or a remote frame: refused.
  TEST_ASSERT_FALSE(cs::decode(raw(0x41, {0, 0, 0, 0}), &hb));
  CanFrame rtr = raw(0x41, {0, 0, 0, 0, 8, 0, 0, 0});
  rtr.rtr = true;
  TEST_ASSERT_FALSE(cs::decode(rtr, &hb));
}

void test_decode_replies_and_commands() {
  cs::EncoderEstimates est;
  TEST_ASSERT_TRUE(cs::decode(raw(0x49, {0x00, 0x00, 0x20, 0x40, 0x00, 0x00, 0x00, 0xBF}), &est));
  TEST_ASSERT_EQUAL_FLOAT(2.5f, est.pos);
  TEST_ASSERT_EQUAL_FLOAT(-0.5f, est.vel);
  TEST_ASSERT_FALSE(cs::decode(raw(0x49, {0, 0, 0, 0}), &est));

  cs::InputPos in;
  TEST_ASSERT_TRUE(cs::decode(cs::setInputPos(kNode, cs::InputPos{3.25f, -1.234f, 0.5f}), &in));
  TEST_ASSERT_EQUAL_FLOAT(3.25f, in.pos);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, -1.234f, in.vel_ff);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, in.torque_ff);

  cs::ControllerMode mode;
  TEST_ASSERT_TRUE(cs::decode(raw(0x4B, {0x03, 0, 0, 0, 0x05, 0, 0, 0}), &mode));
  TEST_ASSERT_EQUAL(cs::ControlMode::PositionControl, mode.control);
  TEST_ASSERT_EQUAL(cs::InputMode::TrapTraj, mode.input);

  cs::VelGains gains;
  TEST_ASSERT_TRUE(cs::decode(cs::setVelGains(kNode, cs::VelGains{0.125f, 0.25f}), &gains));
  TEST_ASSERT_EQUAL_FLOAT(0.125f, gains.vel_gain);
  TEST_ASSERT_EQUAL_FLOAT(0.25f, gains.vel_integrator_gain);

  uint32_t state;
  TEST_ASSERT_TRUE(cs::decodeAxisState(raw(0x47, {0x08, 0, 0, 0}), &state));
  TEST_ASSERT_EQUAL_UINT32(8, state);
  float vbus;
  TEST_ASSERT_TRUE(cs::decodeF32(raw(0x57, {0x00, 0x00, 0xC0, 0x41, 0, 0, 0, 0}), &vbus));
  TEST_ASSERT_EQUAL_FLOAT(24.0f, vbus);
  cs::Iq iq;
  TEST_ASSERT_TRUE(cs::decode(cs::iq(kNode, cs::Iq{1.5f, -2.0f}), &iq));
  TEST_ASSERT_EQUAL_FLOAT(1.5f, iq.setpoint);
  TEST_ASSERT_EQUAL_FLOAT(-2.0f, iq.measured);
}

void test_frame_bits_worst_case_stuffing() {
  TEST_ASSERT_EQUAL_UINT32(135, cs::frameBits(cs::setInputPos(kNode, cs::InputPos{})));
  TEST_ASSERT_EQUAL_UINT32(55, cs::frameBits(cs::clearErrors(kNode)));
  TEST_ASSERT_EQUAL_UINT32(55, cs::frameBits(cs::request(kNode, cs::Cmd::GetIq)));  // no data bits
  TEST_ASSERT_EQUAL_UINT32(95, cs::frameBits(cs::setPosGain(kNode, 1.0f)));  // 4 bytes: 79 + 16
  CanFrame ext = cs::setInputPos(kNode, cs::InputPos{});
  ext.extended = true;
  TEST_ASSERT_EQUAL_UINT32(160, cs::frameBits(ext));
}

// ---- SimCanBus ------------------------------------------------------------------------

namespace {
struct Recorder : SimCanNode {
  CanFrame frames[64];
  int count = 0;
  float time = 0.0f;
  void onFrame(const CanFrame& f) override {
    if (count < 64) frames[count] = f;
    ++count;
  }
  void step(float dt) override { time += dt; }
};
}  // namespace

void test_bus_delivers_in_order_on_advance() {
  auto bus = std::make_unique<SimCanBus>();
  Recorder node;
  TEST_ASSERT_TRUE(bus->attach(&node));
  CanFrame f;
  TEST_ASSERT_FALSE(bus->send(cs::clearErrors(1)));  // not begun
  TEST_ASSERT_FALSE(bus->healthy());
  TEST_ASSERT_TRUE(bus->begin());
  TEST_ASSERT_TRUE(bus->healthy());
  TEST_ASSERT_TRUE(bus->send(cs::clearErrors(1)));
  TEST_ASSERT_TRUE(bus->send(cs::setPosGain(1, 3.0f)));
  TEST_ASSERT_EQUAL(0, node.count);  // nothing before the clock moves
  bus->advance(kDt);
  TEST_ASSERT_EQUAL(2, node.count);
  TEST_ASSERT_EQUAL_HEX32(0x38, node.frames[0].id);
  TEST_ASSERT_EQUAL_HEX32(0x3A, node.frames[1].id);
  TEST_ASSERT_FLOAT_WITHIN(1e-9f, kDt, node.time);

  TEST_ASSERT_TRUE(bus->sendFromNode(cs::heartbeat(1, cs::Heartbeat{})));
  TEST_ASSERT_FALSE(bus->receive(&f));
  bus->advance(kDt);
  TEST_ASSERT_TRUE(bus->receive(&f));
  TEST_ASSERT_EQUAL_HEX32(0x21, f.id);
  TEST_ASSERT_FALSE(bus->receive(&f));
  CanFrame too_long = cs::clearErrors(1);
  too_long.len = 9;
  TEST_ASSERT_FALSE(bus->send(too_long));
  // Counted since begin(): the refused send before it isn't.
  TEST_ASSERT_EQUAL_UINT32(2, bus->stats().sent);
  TEST_ASSERT_EQUAL_UINT32(1, bus->stats().received);
  TEST_ASSERT_EQUAL_UINT32(1, bus->stats().tx_dropped);
}

void test_bus_delay_and_drop_injection() {
  auto bus = std::make_unique<SimCanBus>();
  Recorder node;
  bus->attach(&node);
  bus->begin();
  bus->setDelayUs(5000, SimCanBus::Applies::HostToNodes);
  bus->send(cs::clearErrors(1));
  for (int i = 0; i < 4; ++i) bus->advance(kDt);
  TEST_ASSERT_EQUAL(0, node.count);
  bus->advance(kDt);
  TEST_ASSERT_EQUAL(1, node.count);  // after 5 ms
  bus->setDelayUs(0);

  bus->dropNext(2, SimCanBus::Applies::HostToNodes);
  for (int i = 0; i < 3; ++i) bus->send(cs::setPosGain(1, static_cast<float>(i)));
  bus->advance(kDt);
  TEST_ASSERT_EQUAL(2, node.count);  // only the third got through
  float gain;
  cs::decodeF32(node.frames[1], &gain);
  TEST_ASSERT_EQUAL_FLOAT(2.0f, gain);

  bus->dropEvery(3, SimCanBus::Applies::NodesToHost);
  for (int i = 0; i < 9; ++i) bus->sendFromNode(cs::heartbeat(1, cs::Heartbeat{}));
  bus->advance(kDt);
  CanFrame f;
  int got = 0;
  while (bus->receive(&f)) ++got;
  TEST_ASSERT_EQUAL(6, got);

  // The log has everything, the lost frames marked.
  uint32_t dropped = 0;
  for (uint32_t i = 0; i < bus->logSize(); ++i) dropped += bus->logAt(i).dropped ? 1 : 0;
  TEST_ASSERT_EQUAL_UINT32(1 + 3 + 9, bus->logSize());
  TEST_ASSERT_EQUAL_UINT32(2 + 3, dropped);
  TEST_ASSERT_EQUAL(SimCanBus::Direction::HostToNodes, bus->logAt(0).dir);
  TEST_ASSERT_EQUAL(SimCanBus::Direction::NodesToHost, bus->logAt(12).dir);
}

void test_bus_off_and_overrun() {
  auto bus = std::make_unique<SimCanBus>();
  bus->begin();
  bus->setBusOff(true);
  TEST_ASSERT_FALSE(bus->healthy());
  TEST_ASSERT_FALSE(bus->send(cs::clearErrors(1)));
  TEST_ASSERT_FALSE(bus->sendFromNode(cs::clearErrors(1)));
  TEST_ASSERT_EQUAL_UINT32(1, bus->nodeDropped());
  bus->setBusOff(false);
  for (int i = 0; i < SimCanBus::kRxSize + 5; ++i) bus->sendFromNode(cs::clearErrors(1));
  bus->advance(kDt);
  TEST_ASSERT_EQUAL_UINT32(5, bus->stats().rx_overruns);
}

void test_bus_load_from_the_log() {
  auto bus = std::make_unique<SimCanBus>();
  bus->begin();
  // 100 eight-byte frames in one second at 250 kbit/s: 100 · 135 / 250000.
  for (int i = 0; i < 1000; ++i) {
    if (i % 10 == 0) bus->send(cs::setInputPos(kNode, cs::InputPos{}));
    bus->advance(kDt);
  }
  TEST_ASSERT_FLOAT_WITHIN(1e-9, 0.054, bus->busLoad(0, 1000000, 250000));
  TEST_ASSERT_FLOAT_WITHIN(1e-9, 0.0, bus->busLoad(5, 5, 250000));
  TEST_ASSERT_EQUAL_UINT32(1000000, bus->nowUs());
}

void test_bus_log_keeps_the_newest() {
  auto bus = std::make_unique<SimCanBus>();
  bus->begin();
  for (uint32_t i = 0; i < SimCanBus::kLogSize + 10; ++i) {
    bus->send(cs::setPosGain(1, static_cast<float>(i)));
    if (i % 100 == 0) bus->advance(kDt);
  }
  TEST_ASSERT_EQUAL_UINT32(SimCanBus::kLogSize, bus->logSize());
  TEST_ASSERT_EQUAL_UINT32(SimCanBus::kLogSize + 10, bus->logTotal());
  float first;
  cs::decodeF32(bus->logAt(0).frame, &first);
  TEST_ASSERT_EQUAL_FLOAT(10.0f, first);
}

// ---- SimODrive ------------------------------------------------------------------------

void test_odrive_heartbeat_every_100_ms() {
  auto b = bench();
  b->run(1.0f);
  TEST_ASSERT_EQUAL(10, b->count(cs::Cmd::Heartbeat));
  cs::Heartbeat hb;
  TEST_ASSERT_TRUE(cs::decode(*b->last(cs::Cmd::Heartbeat), &hb));
  TEST_ASSERT_EQUAL(cs::AxisState::Idle, hb.state);
  TEST_ASSERT_EQUAL_HEX32(0, hb.axis_error);
  // Every frame on the bus has node 2's id.
  for (uint32_t i = 0; i < b->bus.logSize(); ++i) {
    TEST_ASSERT_EQUAL_UINT8(kNode, cs::nodeOf(b->bus.logAt(i).frame.id));
  }
  // The heartbeats are 100 ms apart on the bus clock.
  uint32_t prev = 0;
  bool first = true;
  for (uint32_t i = 0; i < b->bus.logSize(); ++i) {
    const uint32_t t = b->bus.logAt(i).t_us;
    if (!first) TEST_ASSERT_UINT32_WITHIN(1000, 100000, t - prev);
    prev = t;
    first = false;
  }
}

void test_odrive_enters_closed_loop_holding_where_it_is() {
  auto b = bench();
  b->odrive.setPosition(1.25f);
  b->enable();
  TEST_ASSERT_EQUAL(cs::AxisState::ClosedLoopControl, b->odrive.state());
  TEST_ASSERT_EQUAL(cs::ControlMode::VelocityControl, b->odrive.controlMode());
  TEST_ASSERT_EQUAL_FLOAT(1.25f, b->odrive.inputPos());
  b->run(0.5f);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 1.25f, b->odrive.position());
  cs::Heartbeat hb;
  cs::decode(*b->last(cs::Cmd::Heartbeat), &hb);
  TEST_ASSERT_EQUAL(cs::AxisState::ClosedLoopControl, hb.state);
}

void test_odrive_trap_traj_move_reaches_the_target() {
  auto b = bench();
  b->enable();
  b->positionMode();
  b->bus.send(cs::setInputPos(kNode, cs::InputPos{0.5f, 0.0f, 0.0f}));
  b->run(0.2f);
  TEST_ASSERT_FALSE(b->odrive.trajDone());
  TEST_ASSERT_TRUE(b->odrive.position() > 0.0f && b->odrive.position() < 0.5f);
  // 0.5 turn at 0.5 turns/s² (a triangle): 2·sqrt(0.5/0.5) = 2 s, plus settling.
  b->run(2.5f);
  TEST_ASSERT_TRUE(b->odrive.trajDone());
  TEST_ASSERT_FLOAT_WITHIN(0.005f, 0.5f, b->odrive.position());  // 1 % of the move
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, b->odrive.velocity());
  cs::Heartbeat hb;
  cs::decode(*b->last(cs::Cmd::Heartbeat), &hb);
  TEST_ASSERT_TRUE(hb.traj_done);
}

void test_odrive_trap_traj_respects_its_limits() {
  auto b = bench();
  b->enable();
  b->positionMode();
  b->bus.send(cs::setInputPos(kNode, cs::InputPos{-10.0f, 0.0f, 0.0f}));
  float peak = 0.0f;
  for (int i = 0; i < 6000; ++i) {
    b->run(kDt);
    peak = std::fmax(peak, std::fabs(b->odrive.velocity()));
  }
  // traj vel_limit 2 turns/s, small overshoot from the loop.
  TEST_ASSERT_TRUE(peak > 1.9f);
  TEST_ASSERT_TRUE(peak < 2.1f);
}

void test_odrive_passthrough_position_and_velocity_ramp() {
  auto b = bench();
  b->enable();
  b->bus.send(cs::setInputVel(kNode, cs::InputVel{1.0f, 0.0f}));
  b->run(0.5f);
  // VEL_RAMP at 1 turn/s²: half-way after 0.5 s.
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.5f, b->odrive.velocity());
  b->run(1.0f);
  TEST_ASSERT_FLOAT_WITHIN(0.02f, 1.0f, b->odrive.velocity());

  const float target = b->odrive.position() + 0.1f;
  b->bus.send(cs::setInputPos(kNode, cs::InputPos{target, 0.0f, 0.0f}));
  b->bus.send(cs::setControllerMode(kNode, cs::ControlMode::PositionControl,
                                    cs::InputMode::Passthrough));
  b->run(1.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, target, b->odrive.position());
}

void test_odrive_idle_coasts_without_torque() {
  auto b = bench();
  b->enable();
  b->bus.send(cs::setInputVel(kNode, cs::InputVel{2.0f, 0.0f}));
  b->run(2.5f);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 2.0f, b->odrive.velocity());
  b->bus.send(cs::setAxisState(kNode, cs::AxisState::Idle));
  b->run(0.001f);
  TEST_ASSERT_EQUAL(cs::AxisState::Idle, b->odrive.state());
  TEST_ASSERT_EQUAL_FLOAT(0.0f, b->odrive.torque());
  b->run(3.0f);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, b->odrive.velocity());  // friction stopped it
}

void test_odrive_axis_error_goes_idle_and_is_reported() {
  auto b = bench();
  b->enable();
  b->odrive.injectAxisError(cs::axis_error::kEncoderFailed);
  TEST_ASSERT_EQUAL(cs::AxisState::Idle, b->odrive.state());
  b->run(0.2f);
  cs::Heartbeat hb;
  cs::decode(*b->last(cs::Cmd::Heartbeat), &hb);
  TEST_ASSERT_EQUAL_HEX32(cs::axis_error::kEncoderFailed, hb.axis_error);
  TEST_ASSERT_TRUE(hb.encoder_error);
  TEST_ASSERT_EQUAL(cs::AxisState::Idle, hb.state);

  // CLOSED_LOOP is refused while the error is latched, and INVALID_STATE added.
  b->bus.send(cs::setAxisState(kNode, cs::AxisState::ClosedLoopControl));
  b->run(0.01f);
  TEST_ASSERT_EQUAL(cs::AxisState::Idle, b->odrive.state());
  TEST_ASSERT_EQUAL_HEX32(cs::axis_error::kEncoderFailed | cs::axis_error::kInvalidState,
                          b->odrive.axisError());
  // Clear_Errors, then it can enable again.
  b->bus.send(cs::clearErrors(kNode));
  b->bus.send(cs::setAxisState(kNode, cs::AxisState::ClosedLoopControl));
  b->run(0.01f);
  TEST_ASSERT_EQUAL_HEX32(0, b->odrive.axisError());
  TEST_ASSERT_EQUAL(cs::AxisState::ClosedLoopControl, b->odrive.state());
}

void test_odrive_answers_remote_frames() {
  auto b = bench();
  b->odrive.setPosition(0.75f);
  b->bus.send(cs::request(kNode, cs::Cmd::GetEncoderEstimates));
  b->bus.send(cs::request(kNode, cs::Cmd::GetVbusVoltage));
  b->bus.send(cs::request(kNode, cs::Cmd::GetIq));
  b->run(0.003f);
  cs::EncoderEstimates est;
  TEST_ASSERT_TRUE(cs::decode(*b->last(cs::Cmd::GetEncoderEstimates), &est));
  TEST_ASSERT_EQUAL_FLOAT(0.75f, est.pos);
  float vbus;
  TEST_ASSERT_TRUE(cs::decodeF32(*b->last(cs::Cmd::GetVbusVoltage), &vbus));
  TEST_ASSERT_EQUAL_FLOAT(24.0f, vbus);
  cs::Iq iq;
  TEST_ASSERT_TRUE(cs::decode(*b->last(cs::Cmd::GetIq), &iq));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, iq.measured);
  // A data frame with a Get_* id (another device's reply) gets no answer.
  const int before = b->count(cs::Cmd::GetEncoderEstimates);
  b->bus.send(cs::encoderEstimates(kNode, cs::EncoderEstimates{}));
  b->run(0.003f);
  TEST_ASSERT_EQUAL(before, b->count(cs::Cmd::GetEncoderEstimates));
}

void test_odrive_gain_frames_change_its_config() {
  auto b = bench();
  b->bus.send(cs::setPosGain(kNode, 35.0f));
  b->bus.send(cs::setVelGains(kNode, cs::VelGains{0.3f, 0.6f}));
  b->bus.send(cs::setPosGain(kNode, -1.0f));  // not usable: ignored
  b->run(0.002f);
  TEST_ASSERT_EQUAL_FLOAT(35.0f, b->odrive.config().pos_gain);
  TEST_ASSERT_EQUAL_FLOAT(0.3f, b->odrive.config().vel_gain);
  TEST_ASSERT_EQUAL_FLOAT(0.6f, b->odrive.config().vel_integrator_gain);
  TEST_ASSERT_EQUAL_UINT32(2, b->odrive.received(cs::Cmd::SetPosGain));
  TEST_ASSERT_EQUAL_UINT32(1, b->odrive.received(cs::Cmd::SetVelGains));
}

void test_odrive_ignores_other_nodes_and_goes_silent_offline() {
  auto b = bench();
  b->bus.send(cs::setAxisState(3, cs::AxisState::ClosedLoopControl));
  b->run(0.01f);
  TEST_ASSERT_EQUAL(cs::AxisState::Idle, b->odrive.state());

  b->run(0.2f);
  b->odrive.setOnline(false);
  const int heartbeats = b->count(cs::Cmd::Heartbeat);
  b->bus.send(cs::setAxisState(kNode, cs::AxisState::ClosedLoopControl));
  b->bus.send(cs::request(kNode, cs::Cmd::GetEncoderEstimates));
  b->run(0.6f);
  TEST_ASSERT_EQUAL(heartbeats, b->count(cs::Cmd::Heartbeat));
  TEST_ASSERT_EQUAL(0, b->count(cs::Cmd::GetEncoderEstimates));
  TEST_ASSERT_EQUAL(cs::AxisState::Idle, b->odrive.state());
  b->odrive.setOnline(true);
  b->run(0.2f);
  TEST_ASSERT_TRUE(b->count(cs::Cmd::Heartbeat) > heartbeats);
}

void test_odrive_cyclic_encoder_estimates() {
  auto b = bench();
  b->odrive.config().encoder_ms = 10;
  b->run(1.0f);
  TEST_ASSERT_EQUAL(100, b->count(cs::Cmd::GetEncoderEstimates));
  b->odrive.config().heartbeat_ms = 0;
  b->run(0.002f);  // a heartbeat sent in the last tick arrives in the next
  const int heartbeats = b->count(cs::Cmd::Heartbeat);
  b->run(0.5f);
  TEST_ASSERT_EQUAL(heartbeats, b->count(cs::Cmd::Heartbeat));
}

void test_odrive_blocked_shaft_builds_an_error() {
  auto b = bench();
  b->enable();
  b->positionMode();
  b->odrive.setBlocked(true);
  b->bus.send(cs::setInputPos(kNode, cs::InputPos{1.0f, 0.0f, 0.0f}));
  b->run(1.0f);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, b->odrive.position());
  TEST_ASSERT_TRUE(b->odrive.posSetpoint() > 0.2f);
  // The torque saturates at current_lim · torque_constant.
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.4f, b->odrive.torque());
}

void test_two_odrives_share_a_bus() {
  auto bus = std::make_unique<SimCanBus>();
  SimODrive a(*bus, 2);
  SimODrive c(*bus, 3);
  bus->begin();
  bus->send(cs::setAxisState(3, cs::AxisState::ClosedLoopControl));
  for (int i = 0; i < 1000; ++i) bus->advance(kDt);
  TEST_ASSERT_EQUAL(cs::AxisState::Idle, a.state());
  TEST_ASSERT_EQUAL(cs::AxisState::ClosedLoopControl, c.state());
  int from2 = 0;
  int from3 = 0;
  CanFrame f;
  while (bus->receive(&f)) {
    from2 += cs::is(f, 2, cs::Cmd::Heartbeat) ? 1 : 0;
    from3 += cs::is(f, 3, cs::Cmd::Heartbeat) ? 1 : 0;
  }
  // The receive queue holds 64; 20 heartbeats fit.
  TEST_ASSERT_EQUAL(10, from2);
  TEST_ASSERT_EQUAL(10, from3);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_the_id_is_node_shifted_5_or_cmd);
  RUN_TEST(test_set_axis_state_and_controller_mode_frames);
  RUN_TEST(test_input_frames);
  RUN_TEST(test_gain_frames);
  RUN_TEST(test_requests_are_remote_frames_of_length_8);
  RUN_TEST(test_decode_heartbeat);
  RUN_TEST(test_decode_replies_and_commands);
  RUN_TEST(test_frame_bits_worst_case_stuffing);
  RUN_TEST(test_bus_delivers_in_order_on_advance);
  RUN_TEST(test_bus_delay_and_drop_injection);
  RUN_TEST(test_bus_off_and_overrun);
  RUN_TEST(test_bus_load_from_the_log);
  RUN_TEST(test_bus_log_keeps_the_newest);
  RUN_TEST(test_odrive_heartbeat_every_100_ms);
  RUN_TEST(test_odrive_enters_closed_loop_holding_where_it_is);
  RUN_TEST(test_odrive_trap_traj_move_reaches_the_target);
  RUN_TEST(test_odrive_trap_traj_respects_its_limits);
  RUN_TEST(test_odrive_passthrough_position_and_velocity_ramp);
  RUN_TEST(test_odrive_idle_coasts_without_torque);
  RUN_TEST(test_odrive_axis_error_goes_idle_and_is_reported);
  RUN_TEST(test_odrive_answers_remote_frames);
  RUN_TEST(test_odrive_gain_frames_change_its_config);
  RUN_TEST(test_odrive_ignores_other_nodes_and_goes_silent_offline);
  RUN_TEST(test_odrive_cyclic_encoder_estimates);
  RUN_TEST(test_odrive_blocked_shaft_builds_an_error);
  RUN_TEST(test_two_odrives_share_a_bus);
  return UNITY_END();
}
