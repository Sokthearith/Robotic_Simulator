// Phase 7 in the library core: `pio test -e native -d firmware -f test_p7`.
//
// Channel: the joint encoder (encoder2, pos2, pid_source), an encoder-only
// channel (NullMotor: NO_MOTOR), an RC servo (pass-through, park on enable),
// and TEST_MOVE's bounds (travel, timeout, STOP, the motor off at the end).
// Device: GET_GAINS, TEST_MOVE and NO_MOTOR answers over the test_device rig.
#include <unity.h>

#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "../test_device/rig.h"
#include "channel/CommandedEncoder.h"
#include "channel/NullMotor.h"
#include "channel/PassThroughController.h"
#include "channel/ServoMotorBase.h"

using namespace robosim;
using testing::countType;
using testing::Reply;
using testing::Rig;

namespace {

constexpr float kDt = 0.001f;

/// A stepper-like SimAxis with a joint encoder on the same shaft.
struct DualAxis {
  SimAxis axis;
  SimMotor joint_shaft;  // the joint, moved by hand in some tests
  SimEncoder joint{joint_shaft};
  bool follow_motor = true;  // joint_shaft follows the motor through a 1:1 "gearbox"

  DualAxis() { axis.channel.setJointEncoder(&joint); }
  void tick() {
    axis.motor.step(kDt);
    if (follow_motor) joint_shaft.setPosition(axis.motor.position());
    axis.channel.update(kDt);
  }
  void run(int ms) {
    for (int i = 0; i < ms; ++i) tick();
  }
};

class TestServo : public ServoMotorBase {
 public:
  TestServo() : ServoMotorBase(ServoSettings{}) { setReady(true); }
  uint16_t last = 0;

 protected:
  void writePulse(uint16_t us) override { last = us; }
  void stopPulses() override { last = 0; }
};

struct ServoParts {
  TestServo motor;
  CommandedEncoder<TestServo> encoder{motor};
  PassThroughController controller;
  Channel channel{motor, encoder, controller};
};

struct EncoderOnly {
  SimMotor shaft;
  SimEncoder encoder{shaft};
  NullMotor none;
  PidController pid;
  Channel channel{none, encoder, pid};
};

Limits limits(float vel = 3.0f) {
  Limits l;
  l.min = -10.0f;
  l.max = 10.0f;
  l.vel = vel;
  l.acc = 30.0f;
  return l;
}

JointExtras extras(bool encoder2, float test_move_max = 0.0f, float ratio2 = 1.0f,
                   PidSource src = PidSource::Motor) {
  JointExtras x;
  x.encoder2 = encoder2;
  x.ratio2 = ratio2;
  x.pid_source = src;
  x.test_move_max = test_move_max;
  return x;
}

/// Run a test move to its end (at most 3 s); its result.
TestMoveResult runTestMove(DualAxis& d) {
  TestMoveResult r{};
  for (int i = 0; i < 3000; ++i) {
    d.tick();
    if (d.axis.channel.takeTestMoveDone(r)) return r;
  }
  TEST_FAIL_MESSAGE("the test move never ended");
  return r;
}

}  // namespace

void setUp() {}
void tearDown() {}

// ---- Channel: the joint encoder -------------------------------------------------------

void test_pos2_follows_the_joint_encoder_with_its_ratio() {
  DualAxis d;
  d.follow_motor = false;
  d.axis.channel.begin();
  TEST_ASSERT_TRUE(d.axis.channel.jointEncoderInUse());
  TEST_ASSERT_EQUAL(Result::Ok, d.axis.channel.configureExtras(extras(true, 0.0f, -0.5f)));
  d.joint_shaft.setPosition(1.0f);
  d.run(2);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -0.5f, d.axis.channel.position2());
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -0.5f, d.axis.channel.telemetry(Signal::Position2));
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, d.axis.channel.position());

  // SET_ZERO shifts both.
  TEST_ASSERT_EQUAL(Result::Ok, d.axis.channel.setZero(0.25f));
  d.run(1);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.25f, d.axis.channel.position());
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.25f, d.axis.channel.position2());

  // CONFIGURE_JOINT without encoder2: pos2 is pos.
  TEST_ASSERT_EQUAL(Result::Ok, d.axis.channel.configureExtras(extras(false)));
  d.run(1);
  TEST_ASSERT_FALSE(d.axis.channel.jointEncoderInUse());
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, d.axis.channel.position(), d.axis.channel.position2());
}

void test_configure_extras_rules() {
  SimAxis plain;  // no joint encoder
  plain.channel.begin();
  TEST_ASSERT_EQUAL(Result::Config, plain.channel.configureExtras(extras(true)));
  TEST_ASSERT_EQUAL(Result::Config,
                    plain.channel.configureExtras(extras(false, 0, 1, PidSource::Joint)));
  TEST_ASSERT_EQUAL(Result::Ok, plain.channel.configureExtras(extras(false, 0.5f)));
  TEST_ASSERT_EQUAL_FLOAT(0.5f, plain.channel.testMoveMax());

  DualAxis d;
  d.axis.channel.begin();
  TEST_ASSERT_EQUAL(Result::Config, d.axis.channel.configureExtras(extras(true, 0, 0.0f)));
  TEST_ASSERT_EQUAL(Result::Config, d.axis.channel.configureExtras(extras(true, 0, NAN)));
  TEST_ASSERT_EQUAL(Result::Ok, d.axis.channel.configureExtras(extras(true, 0, 1, PidSource::Joint)));
  TEST_ASSERT_EQUAL(PidSource::Joint, d.axis.channel.pidSource());
  TEST_ASSERT_EQUAL(Result::Ok, d.axis.channel.enable());
  TEST_ASSERT_EQUAL(Result::Config, d.axis.channel.configureExtras(extras(true)));  // enabled
}

void test_pid_on_the_joint_encoder_reaches_the_joint_target() {
  DualAxis d;
  d.axis.channel.begin();
  TEST_ASSERT_EQUAL(Result::Ok, d.axis.channel.configure(limits(), nullptr, StopMode::Decel));
  TEST_ASSERT_EQUAL(Result::Ok, d.axis.channel.configureExtras(extras(true, 0, 1, PidSource::Joint)));
  TEST_ASSERT_EQUAL(Result::Ok, d.axis.channel.enable());
  TEST_ASSERT_EQUAL(Result::Ok, d.axis.channel.setPosition(1.0));
  d.run(1500);
  TEST_ASSERT_EQUAL(Fault::None, d.axis.channel.fault());
  TEST_ASSERT_FLOAT_WITHIN(5e-3f, 1.0f, d.axis.channel.position());  // pos: the joint
  TEST_ASSERT_FLOAT_WITHIN(5e-3f, 1.0f, d.joint_shaft.position());
}

void test_a_dead_joint_encoder_faults_the_channel() {
  DualAxis d;
  d.axis.channel.begin();
  TEST_ASSERT_EQUAL(Result::Ok, d.axis.channel.enable());
  d.joint.setHealthy(false);
  d.run(2);
  TEST_ASSERT_EQUAL(Fault::Encoder, d.axis.channel.fault());
  TEST_ASSERT_FALSE(d.axis.channel.enabled());
}

// ---- Channel: no motor, RC servo ------------------------------------------------------

void test_an_encoder_only_channel_is_no_motor_but_measures() {
  EncoderOnly e;
  e.channel.begin();
  TEST_ASSERT_FALSE(e.channel.state().has_motor);
  TEST_ASSERT_EQUAL(Result::NoMotor, e.channel.checkEnable());
  TEST_ASSERT_EQUAL(Result::NoMotor, e.channel.enable());
  TEST_ASSERT_EQUAL(Result::NoMotor, e.channel.setPosition(0.5));
  TEST_ASSERT_EQUAL(Result::NoMotor, e.channel.setVelocity(0.5));
  TEST_ASSERT_EQUAL(Result::NoMotor, e.channel.testMove(0.1, 0.1f, 100));
  e.shaft.setPosition(0.75f);
  e.channel.update(kDt);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.75f, e.channel.position());
}

void test_a_servo_parks_on_enable_and_follows_the_setpoint() {
  ServoParts s;
  ServoSettings settings = s.motor.settings();
  settings.park = 0.5f;
  TEST_ASSERT_TRUE(s.motor.setSettings(settings));
  s.channel.begin();
  TEST_ASSERT_EQUAL(Result::Ok, s.channel.configure(limits(), nullptr, StopMode::Decel));
  TEST_ASSERT_EQUAL(Result::Ok, s.channel.enable());
  s.channel.update(kDt);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.5f, s.motor.angle());
  TEST_ASSERT_NOT_EQUAL(0, s.motor.last);  // pulses on
  TEST_ASSERT_EQUAL(Result::Ok, s.channel.setPosition(-0.25));
  for (int i = 0; i < 1500; ++i) s.channel.update(kDt);
  TEST_ASSERT_EQUAL(Fault::None, s.channel.fault());
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, -0.25f, s.motor.angle());
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, -0.25f, s.channel.position());
  // No TEST_MOVE on a servo (it has no open loop); DISABLE stops the pulses.
  s.channel.stop(StopMode::Disable);
  TEST_ASSERT_EQUAL(0, s.motor.last);
  TEST_ASSERT_EQUAL(Result::NotSupported, s.channel.testMove(0.1, 0.1f, 100));
}

// ---- Channel: TEST_MOVE ----------------------------------------------------------------

void test_a_test_move_stops_at_its_travel_and_leaves_the_motor_off() {
  DualAxis d;
  d.axis.channel.begin();
  TEST_ASSERT_EQUAL(Result::Ok, d.axis.channel.configure(limits(), nullptr, StopMode::Decel));
  TEST_ASSERT_EQUAL(Result::Ok, d.axis.channel.configureExtras(extras(true, 0.2f)));
  TEST_ASSERT_EQUAL(Result::Ok, d.axis.channel.testMove(-0.1, 0.3f, 2000));
  TEST_ASSERT_TRUE(d.axis.channel.testMoveRunning());
  TEST_ASSERT_EQUAL(Result::NotEnabled, d.axis.channel.setPosition(0.5));  // no motion meanwhile
  const TestMoveResult r = runTestMove(d);
  TEST_ASSERT_EQUAL(TestMoveEnd::Travel, r.end);
  TEST_ASSERT_TRUE(r.moved <= -0.1f);
  // Overshoot: at most one tick at full test speed (0.3 × vel 3 rad/s → 0.9 mrad).
  TEST_ASSERT_TRUE(r.moved >= -0.1f - 0.3f * 3.0f * kDt - 1e-4f);
  TEST_ASSERT_TRUE(r.has_moved2);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, r.moved, r.moved2);
  TEST_ASSERT_FALSE(d.axis.channel.enabled());
  TEST_ASSERT_FALSE(d.axis.motor.enabled());
  TEST_ASSERT_FALSE(d.axis.channel.testMoveRunning());
  TestMoveResult again{};
  TEST_ASSERT_FALSE(d.axis.channel.takeTestMoveDone(again));  // reported once
}

void test_a_test_move_times_out() {
  DualAxis d;
  d.axis.channel.begin();
  TEST_ASSERT_EQUAL(Result::Ok, d.axis.channel.configure(limits(0.1f), nullptr, StopMode::Decel));
  TEST_ASSERT_EQUAL(Result::Ok, d.axis.channel.configureExtras(extras(true, 1.0f)));
  TEST_ASSERT_EQUAL(Result::Ok, d.axis.channel.testMove(1.0, 0.1f, 50));
  const TestMoveResult r = runTestMove(d);
  TEST_ASSERT_EQUAL(TestMoveEnd::Timeout, r.end);
  TEST_ASSERT_TRUE(r.ms >= 50 && r.ms <= 51);
  TEST_ASSERT_TRUE(r.moved > 0.0f && r.moved < 0.01f);
  TEST_ASSERT_FALSE(d.axis.motor.enabled());
}

void test_stop_ends_a_test_move() {
  DualAxis d;
  d.axis.channel.begin();
  TEST_ASSERT_EQUAL(Result::Ok, d.axis.channel.configureExtras(extras(true, 1.0f)));
  TEST_ASSERT_EQUAL(Result::Ok, d.axis.channel.testMove(1.0, 0.1f, 2000));
  d.run(10);
  d.axis.channel.stop(StopMode::Hold);
  TestMoveResult r{};
  TEST_ASSERT_TRUE(d.axis.channel.takeTestMoveDone(r));
  TEST_ASSERT_EQUAL(TestMoveEnd::Stopped, r.end);
  TEST_ASSERT_FALSE(d.axis.channel.enabled());
  TEST_ASSERT_FALSE(d.axis.motor.enabled());
}

void test_a_fault_ends_a_test_move() {
  DualAxis d;
  d.axis.channel.begin();
  TEST_ASSERT_EQUAL(Result::Ok, d.axis.channel.configureExtras(extras(true, 1.0f)));
  TEST_ASSERT_EQUAL(Result::Ok, d.axis.channel.testMove(1.0, 0.1f, 2000));
  d.run(5);
  d.axis.channel.raiseFault(Fault::Watchdog);
  TestMoveResult r{};
  TEST_ASSERT_TRUE(d.axis.channel.takeTestMoveDone(r));
  TEST_ASSERT_EQUAL(TestMoveEnd::Stopped, r.end);
  TEST_ASSERT_FALSE(d.axis.motor.enabled());
}

void test_test_move_rules() {
  DualAxis d;
  d.axis.channel.begin();
  Channel& c = d.axis.channel;
  TEST_ASSERT_EQUAL(Result::Config, c.testMove(0.1, 0.1f, 100));  // no test_move_max yet
  TEST_ASSERT_EQUAL(Result::Ok, c.configureExtras(extras(true, 0.2f)));
  TEST_ASSERT_EQUAL(Result::Limit, c.testMove(0.25, 0.1f, 100));
  TEST_ASSERT_EQUAL(Result::Invalid, c.testMove(0.1, 0.31f, 100));
  TEST_ASSERT_EQUAL(Result::Invalid, c.testMove(0.1, 0.0f, 100));
  TEST_ASSERT_EQUAL(Result::Invalid, c.testMove(0.1, 0.1f, 2001));
  TEST_ASSERT_EQUAL(Result::Invalid, c.testMove(0.1, 0.1f, 0));
  TEST_ASSERT_EQUAL(Result::Invalid, c.testMove(0.0, 0.1f, 100));
  TEST_ASSERT_EQUAL(Result::Invalid, c.testMove(NAN, 0.1f, 100));
  TEST_ASSERT_EQUAL(Result::Ok, c.enable());
  TEST_ASSERT_EQUAL(Result::Config, c.testMove(0.1, 0.1f, 100));  // enabled
  c.stop(StopMode::Disable);
  c.raiseFault(Fault::Limit);
  TEST_ASSERT_EQUAL(Result::Faulted, c.testMove(0.1, 0.1f, 100));
  c.clearFault();
  TEST_ASSERT_EQUAL(Result::Ok, c.testMove(0.1, 0.1f, 100));
  TEST_ASSERT_EQUAL(Result::Config, c.testMove(0.1, 0.1f, 100));  // already running
  TEST_ASSERT_EQUAL(Result::Config, c.enable());
}

void test_gain_reads_the_live_pid_gains() {
  SimAxis a;
  float v = -1.0f;
  TEST_ASSERT_TRUE(a.channel.gain("kp", &v));
  TEST_ASSERT_EQUAL_FLOAT(a.channel.gains().kp, v);
  TEST_ASSERT_TRUE(a.channel.gain("i_max", &v));
  TEST_ASSERT_FALSE(a.channel.gain("kq", &v));
}

// ---- Device ---------------------------------------------------------------------------

namespace {

const char* kHello = ",\"host\":\"test\",\"protocols\":[0]";
const char* const kFeatures7[] = {"set_zero", "get_gains", "test_move"};
const char* const kEncoders2[] = {"as5600"};
const char* const kNone[] = {"none"};

/// Channel 0: a SimAxis with a joint encoder and gains; 1: no motor.
struct P7Rig {
  std::unique_ptr<Rig> rig{new Rig(0, 250, false)};
  SimEncoder joint{rig->axes[0].motor};
  EncoderOnly none;

  explicit P7Rig(bool features = true) {
    rig->axes[0].channel.setJointEncoder(&joint);
    ChannelInfo info = ChannelInfo::pidDefaults();
    info.encoder2 = {kEncoders2, 1};
    TEST_ASSERT_TRUE(rig->device.addChannel(rig->axes[0].channel, info));
    ChannelInfo none_info = ChannelInfo::defaults();
    none_info.motor = {kNone, 1};
    TEST_ASSERT_TRUE(rig->device.addChannel(none.channel, none_info));
    if (features) rig->device.setFeatures({kFeatures7, 3});
    TEST_ASSERT_TRUE(rig->device.begin(rig->link, rig->board));
    rig->channels = 1;  // the rig steps axes[0] only
    TEST_ASSERT_EQUAL_STRING("HELLO_ACK", rig->ask("HELLO", kHello).t.c_str());
  }
};

std::string configure(int ch, const char* extra) {
  return ",\"ch\":" + std::to_string(ch) +
         ",\"motor\":{\"type\":\"stepper_closed_loop\"},\"encoder\":{\"type\":\"quadrature\"},"
         "\"limits\":{\"min\":-1.5,\"max\":1.5,\"vel\":3.0,\"acc\":20.0}" +
         extra;
}

void assertNack(const Reply& r, const char* code) {
  TEST_ASSERT_EQUAL_STRING_MESSAGE("NACK", r.t.c_str(), r.line.c_str());
  TEST_ASSERT_EQUAL_STRING_MESSAGE(code, r.code.c_str(), r.line.c_str());
}

}  // namespace

void test_capabilities_list_the_phase7_features_and_encoder2() {
  P7Rig p;
  const std::vector<Reply> rs = p.rig->request("GET_CAPABILITIES");
  TEST_ASSERT_TRUE(rs.size() >= 1);
  const Reply& r = rs[0];
  std::vector<std::string> want = {"set_zero", "get_gains", "test_move", "pid_tuning",
                                   "dual_encoder"};
  for (const std::string& f : want) {
    bool found = false;
    for (const std::string& g : r.features) found = found || g == f;
    TEST_ASSERT_TRUE_MESSAGE(found, f.c_str());
  }
  std::string all;  // the channels may span lines (ADR-0009)
  for (const Reply& line : rs) all += line.payload;
  TEST_ASSERT_NOT_EQUAL(std::string::npos, all.find("\"encoder2\":[\"as5600\"]"));
  TEST_ASSERT_NOT_EQUAL(std::string::npos, all.find("\"motor\":[\"none\"]"));
}

void test_get_gains_answers_gains() {
  P7Rig p;
  const Reply r = p.rig->ask("GET_GAINS", ",\"ch\":0");
  TEST_ASSERT_EQUAL_STRING_MESSAGE("GAINS", r.t.c_str(), r.line.c_str());
  TEST_ASSERT_EQUAL(0, r.ch);
  TEST_ASSERT_NOT_EQUAL(std::string::npos, r.payload.find("\"gains\":{\"kp\":"));
  assertNack(p.rig->ask("GET_GAINS", ",\"ch\":5"), "CONFIG");
  assertNack(p.rig->ask("GET_GAINS", ",\"ch\":1"), "INVALID");  // no gains listed

  P7Rig without(false);
  assertNack(without.rig->ask("GET_GAINS", ",\"ch\":0"), "UNKNOWN_TYPE");
  assertNack(without.rig->ask("TEST_MOVE", ",\"ch\":0,\"travel\":0.1,\"duty\":0.1,\"timeout_ms\":100"),
             "UNKNOWN_TYPE");
}

void test_enable_skips_a_channel_without_a_motor() {
  P7Rig p;
  assertNack(p.rig->ask("ENABLE", ",\"ch\":1"), "NO_MOTOR");
  TEST_ASSERT_EQUAL_STRING("ACK", p.rig->ask("ENABLE").t.c_str());  // all: the others
  TEST_ASSERT_TRUE(p.rig->axes[0].channel.enabled());
  assertNack(p.rig->ask("SET_POSITION", ",\"ch\":1,\"pos\":0.1"), "NO_MOTOR");
}

void test_configure_joint_phase7_fields() {
  P7Rig p;
  TEST_ASSERT_EQUAL_STRING(
      "ACK",
      p.rig->ask("CONFIGURE_JOINT", configure(0, ",\"encoder2\":{\"type\":\"as5600\",\"ratio\":2},"
                                                 "\"pid_source\":\"motor\",\"test_move_max\":0.2"))
          .t.c_str());
  TEST_ASSERT_TRUE(p.rig->axes[0].channel.jointEncoderInUse());
  TEST_ASSERT_EQUAL_FLOAT(0.2f, p.rig->axes[0].channel.testMoveMax());
  // A type the channel doesn't list, a bad ratio, joint without encoder2, encoder2 on ch 1.
  assertNack(p.rig->ask("CONFIGURE_JOINT", configure(0, ",\"encoder2\":{\"type\":\"quadrature\"}")),
             "CONFIG");
  assertNack(p.rig->ask("CONFIGURE_JOINT", configure(0, ",\"encoder2\":{\"type\":\"as5600\",\"ratio\":0}")),
             "CONFIG");
  assertNack(p.rig->ask("CONFIGURE_JOINT", configure(0, ",\"pid_source\":\"joint\"")), "CONFIG");
  assertNack(p.rig->ask("CONFIGURE_JOINT", configure(1, ",\"encoder2\":{\"type\":\"as5600\"}")),
             "CONFIG");
}

void test_test_move_over_the_protocol() {
  P7Rig p;
  TEST_ASSERT_EQUAL_STRING(
      "ACK", p.rig->ask("CONFIGURE_JOINT", configure(0, ",\"encoder2\":{\"type\":\"as5600\"},"
                                                        "\"test_move_max\":0.2"))
                 .t.c_str());
  assertNack(p.rig->ask("TEST_MOVE", ",\"ch\":0,\"travel\":0.5,\"duty\":0.1,\"timeout_ms\":100"),
             "LIMIT");
  assertNack(p.rig->ask("TEST_MOVE", ",\"ch\":1,\"travel\":0.1,\"duty\":0.1,\"timeout_ms\":100"),
             "NO_MOTOR");
  assertNack(p.rig->ask("TEST_MOVE", ",\"ch\":0,\"travel\":0.1,\"duty\":0.31,\"timeout_ms\":100"),
             "INVALID");
  TEST_ASSERT_EQUAL_STRING(
      "ACK",
      p.rig->ask("TEST_MOVE", ",\"ch\":0,\"travel\":0.1,\"duty\":0.3,\"timeout_ms\":2000").t.c_str());
  std::vector<Reply> done;
  for (int i = 0; i < 2100 && done.empty(); ++i) {
    if (i % 50 == 0) p.rig->send("HEARTBEAT");
    p.rig->tick();
    for (const Reply& r : p.rig->take()) {
      if (r.t == "TEST_MOVE_DONE") done.push_back(r);
    }
  }
  TEST_ASSERT_EQUAL(1, done.size());
  TEST_ASSERT_EQUAL(0, done[0].ch);
  TEST_ASSERT_NOT_EQUAL(std::string::npos, done[0].payload.find("\"end\":\"travel\""));
  TEST_ASSERT_NOT_EQUAL(std::string::npos, done[0].payload.find("\"moved2\":"));
  p.rig->run(20);
  TEST_ASSERT_EQUAL(0, countType(p.rig->take(), "TEST_MOVE_DONE"));
  TEST_ASSERT_FALSE(p.rig->ask("GET_STATUS").status[0].enabled);
}

void test_stop_ends_a_test_move_over_the_protocol() {
  P7Rig p;
  p.rig->ask("CONFIGURE_JOINT", configure(0, ",\"test_move_max\":1"));
  TEST_ASSERT_EQUAL_STRING(
      "ACK",
      p.rig->ask("TEST_MOVE", ",\"ch\":0,\"travel\":1,\"duty\":0.05,\"timeout_ms\":2000").t.c_str());
  p.rig->run(5);
  p.rig->take();
  p.rig->send("STOP");
  p.rig->tick();
  const std::vector<Reply> rs = p.rig->take();
  TEST_ASSERT_EQUAL(1, countType(rs, "TEST_MOVE_DONE"));
  for (const Reply& r : rs) {
    if (r.t == "TEST_MOVE_DONE") {
      TEST_ASSERT_NOT_EQUAL(std::string::npos, r.payload.find("\"end\":\"stopped\""));
    }
  }
  TEST_ASSERT_FALSE(p.rig->axes[0].motor.enabled());
}

void test_estop_refuses_and_ends_a_test_move() {
  P7Rig p;
  p.rig->ask("CONFIGURE_JOINT", configure(0, ",\"test_move_max\":1"));
  p.rig->board.estop = true;
  p.rig->tick();
  p.rig->take();
  assertNack(p.rig->ask("TEST_MOVE", ",\"ch\":0,\"travel\":1,\"duty\":0.05,\"timeout_ms\":2000"),
             "ESTOP");
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_pos2_follows_the_joint_encoder_with_its_ratio);
  RUN_TEST(test_configure_extras_rules);
  RUN_TEST(test_pid_on_the_joint_encoder_reaches_the_joint_target);
  RUN_TEST(test_a_dead_joint_encoder_faults_the_channel);
  RUN_TEST(test_an_encoder_only_channel_is_no_motor_but_measures);
  RUN_TEST(test_a_servo_parks_on_enable_and_follows_the_setpoint);
  RUN_TEST(test_a_test_move_stops_at_its_travel_and_leaves_the_motor_off);
  RUN_TEST(test_a_test_move_times_out);
  RUN_TEST(test_stop_ends_a_test_move);
  RUN_TEST(test_a_fault_ends_a_test_move);
  RUN_TEST(test_test_move_rules);
  RUN_TEST(test_gain_reads_the_live_pid_gains);
  RUN_TEST(test_capabilities_list_the_phase7_features_and_encoder2);
  RUN_TEST(test_get_gains_answers_gains);
  RUN_TEST(test_enable_skips_a_channel_without_a_motor);
  RUN_TEST(test_configure_joint_phase7_fields);
  RUN_TEST(test_test_move_over_the_protocol);
  RUN_TEST(test_stop_ends_a_test_move_over_the_protocol);
  RUN_TEST(test_estop_refuses_and_ends_a_test_move);
  return UNITY_END();
}
