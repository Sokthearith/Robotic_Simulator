// The simple Arduino API (P5-T12, ADR-0015): `pio test -e native -d firmware -f test_easy`.
//
// The example sketches themselves are compiled here, each in its own
// namespace with its own `robot`, against the PC build of the API (simulated
// motors; SimODrive on a SimCanBus for the ODrive). A fake serial port and a
// board with a settable clock stand in for the hardware; loop() is called
// once per simulated millisecond.
//
// Heap: operator new (every form) and, on glibc, malloc/calloc/realloc are
// counted while a sketch's setup() and loop() run. The API must allocate
// nothing, during setup() or after it.
#include <unity.h>

#include <memory>
#include <new>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <RoboSim.h>

#include "easy/ODriveBinding.h"
#include "easy/Parts.h"
#include "channel/AbsoluteEncoderBase.h"
#include "channel/ServoMotorBase.h"
#include "easy/StepCountEncoder.h"
#include "protocol/crc16.h"

// ---- Allocation counting -----------------------------------------------------------

namespace {
bool g_counting = false;
size_t g_news = 0;
size_t g_mallocs = 0;

void* counted(size_t n) {
  if (g_counting) ++g_news;
  void* p = malloc(n == 0 ? 1 : n);
  if (p == nullptr) abort();
  return p;
}
}  // namespace

void* operator new(size_t n) { return counted(n); }
void* operator new[](size_t n) { return counted(n); }
void* operator new(size_t n, const std::nothrow_t&) noexcept { return counted(n); }
void* operator new[](size_t n, const std::nothrow_t&) noexcept { return counted(n); }
void* operator new(size_t n, std::align_val_t a) {
  if (g_counting) ++g_news;
  void* p = aligned_alloc(static_cast<size_t>(a), (n + static_cast<size_t>(a) - 1) &
                                                      ~(static_cast<size_t>(a) - 1));
  if (p == nullptr) abort();
  return p;
}
void* operator new[](size_t n, std::align_val_t a) { return operator new(n, a); }
void operator delete(void* p) noexcept { free(p); }
void operator delete[](void* p) noexcept { free(p); }
void operator delete(void* p, size_t) noexcept { free(p); }
void operator delete[](void* p, size_t) noexcept { free(p); }
void operator delete(void* p, std::align_val_t) noexcept { free(p); }
void operator delete[](void* p, std::align_val_t) noexcept { free(p); }
void operator delete(void* p, size_t, std::align_val_t) noexcept { free(p); }
void operator delete[](void* p, size_t, std::align_val_t) noexcept { free(p); }

#if defined(__GLIBC__)
extern "C" {
void* __libc_malloc(size_t n);
void* __libc_calloc(size_t n, size_t size);
void* __libc_realloc(void* p, size_t n);
void __libc_free(void* p);

void* malloc(size_t n) __THROW {
  if (g_counting) ++g_mallocs;
  return __libc_malloc(n);
}
void* calloc(size_t n, size_t size) __THROW {
  if (g_counting) ++g_mallocs;
  return __libc_calloc(n, size);
}
void* realloc(void* p, size_t n) __THROW {
  if (g_counting) ++g_mallocs;
  return __libc_realloc(p, n);
}
void free(void* p) __THROW { __libc_free(p); }
}
#define HEAP_COUNTS_MALLOC 1
#else
#define HEAP_COUNTS_MALLOC 0
#endif

// ---- The fake hardware -------------------------------------------------------------

namespace {

using namespace robosim;

/// A board with a settable clock (µs).
struct FakeBoard : IBoard {
  uint64_t t_us = 1000000;
  uint64_t micros() override { return t_us; }
  const char* uid() override { return "EASYTEST"; }
};

/// The sketch's serial port: bytes in from the test, bytes out to the test.
/// Fixed buffers: it allocates nothing either.
struct FakeSerial : ITransport {
  static constexpr size_t kIn = 16 * 1024;
  static constexpr size_t kOut = 512 * 1024;
  char in[kIn];
  size_t in_len = 0;
  size_t in_pos = 0;
  char out[kOut];
  size_t out_len = 0;
  size_t seen = 0;  ///< output already looked at by take()
  uint32_t baud = 0;

  void begin(uint32_t b) { baud = b; }
  int available() override { return static_cast<int>(in_len - in_pos); }
  int read() override { return in_pos < in_len ? static_cast<uint8_t>(in[in_pos++]) : -1; }
  size_t write(const uint8_t* data, size_t length) override {
    if (out_len + length > kOut) return 0;
    memcpy(out + out_len, data, length);
    out_len += length;
    return length;
  }

  uint16_t s = 1;  ///< the next message's "s"

  /// Queue {"v":0,"s":<s>,"t":"<type>"<fields>}*CRC\n.
  void send(const char* type, const char* fields = "") {
    char payload[512];
    const int n = snprintf(payload, sizeof(payload), "{\"v\":0,\"s\":%u,\"t\":\"%s\"%s}",
                           static_cast<unsigned>(s++), type, fields);
    char line[540];
    const int m = snprintf(line, sizeof(line), "%s*%04X\n", payload,
                           protocol::crc16(payload, static_cast<size_t>(n)));
    if (in_pos == in_len) in_pos = in_len = 0;
    memcpy(in + in_len, line, static_cast<size_t>(m));
    in_len += static_cast<size_t>(m);
  }

  /// The output since the last take(), as text.
  const char* take() {
    static char text[kOut + 1];
    const size_t n = out_len - seen;
    memcpy(text, out + seen, n);
    text[n] = '\0';
    seen = out_len;
    return text;
  }
};

/// Every protocol line in `text` has a good CRC (debug "#" lines are skipped).
void assertCrcs(const char* text) {
  for (const char* p = text; *p != '\0';) {
    const char* end = strchr(p, '\n');
    TEST_ASSERT_NOT_NULL_MESSAGE(end, "a line without its newline");
    if (*p != '#') {
      const char* star = static_cast<const char*>(memrchr(p, '*', static_cast<size_t>(end - p)));
      TEST_ASSERT_NOT_NULL(star);
      char crc[5];
      snprintf(crc, sizeof(crc), "%04X", protocol::crc16(p, static_cast<size_t>(star - p)));
      TEST_ASSERT_EQUAL_MEMORY(crc, star + 1, 4);
    }
    p = end + 1;
  }
}

void assertHas(const char* text, const char* needle) {
  if (strstr(text, needle) == nullptr) {
    char msg[200];
    snprintf(msg, sizeof(msg), "expected %s", needle);
    TEST_FAIL_MESSAGE(msg);
  }
}

/// A sketch's hardware: its robot gets this board and serial port.
struct Bench {
  FakeBoard board;
  FakeSerial serial;

  void attach(easy::Robot& robot) {
    robot.setBoard(board);
    robot.setNativeLink(serial);
  }
  /// `ms` passes: one loop() per millisecond.
  template <typename Loop>
  void run(int ms, Loop loop) {
    for (int i = 0; i < ms; ++i) {
      board.t_us += 1000;
      loop();
    }
  }
};

}  // namespace

// ---- The example sketches, each with its own robot -----------------------------------

namespace sketch_stepdir {
robosim::easy::Robot robot;
#include "../../lib/RoboSimDevice/examples/02_StepDir/02_StepDir.ino"
}  // namespace sketch_stepdir

namespace sketch_stepdir_heap {
robosim::easy::Robot robot;
#include "../../lib/RoboSimDevice/examples/02_StepDir/02_StepDir.ino"
}  // namespace sketch_stepdir_heap

namespace sketch_odrive {
robosim::easy::Robot robot;
#include "../../lib/RoboSimDevice/examples/01_ODriveCAN/01_ODriveCAN.ino"
}  // namespace sketch_odrive

namespace sketch_servo {
robosim::easy::Robot robot;
#include "../../lib/RoboSimDevice/examples/04_RCServo/04_RCServo.ino"
}  // namespace sketch_servo

namespace sketch_odrive_heap {
robosim::easy::Robot robot;
#include "../../lib/RoboSimDevice/examples/01_ODriveCAN/01_ODriveCAN.ino"
}  // namespace sketch_odrive_heap

void setUp() {}
void tearDown() { g_counting = false; }

namespace {

const char* const kHello = ",\"host\":\"test\",\"protocols\":[0]";

/// CONFIGURE_JOINT's fields for channel 0 with these motor and encoder objects.
const char* configure(const char* motor, const char* encoder) {
  static char fields[400];
  snprintf(fields, sizeof(fields),
           ",\"ch\":0,\"motor\":%s,\"encoder\":%s,"
           "\"limits\":{\"min\":-3.0,\"max\":3.0,\"vel\":5.0,\"acc\":20.0},"
           "\"stop_mode\":\"decel\"",
           motor, encoder);
  return fields;
}

/// The counter itself: it sees operator new and (glibc) malloc.
void test_the_heap_counter_counts() {
  void* (*volatile alloc)(size_t) = &malloc;  // not folded away by the compiler
  g_news = g_mallocs = 0;
  g_counting = true;
  void* a = ::operator new(16);
  void* b = alloc(16);
  g_counting = false;
  ::operator delete(a);
  free(b);
  TEST_ASSERT_EQUAL(1, g_news);
  TEST_ASSERT_EQUAL(HEAP_COUNTS_MALLOC ? 2 : 0, g_mallocs);  // new's own malloc, then alloc
}

// ---- 02_StepDir -------------------------------------------------------------------------

void test_stepdir_sketch_builds_the_channels() {
  static Bench bench;
  bench.attach(sketch_stepdir::robot);
  sketch_stepdir::setup();

  auto& robot = sketch_stepdir::robot;
  TEST_ASSERT_TRUE_MESSAGE(robot.ok(), robot.error());
  TEST_ASSERT_EQUAL(2, robot.jointCount());
  TEST_ASSERT_FALSE(robot.started());  // nothing runs before the first update()
  TEST_ASSERT_EQUAL_STRING("base", robot.joint(0).name());
  TEST_ASSERT_EQUAL(1, robot.joint("shoulder").channel());
  TEST_ASSERT_FALSE(robot.joint("elbow").exists());
  TEST_ASSERT_FALSE(robot.joint(2).exists());
  TEST_ASSERT_EQUAL_STRING("", robot.joint(5).name());

  bench.run(1, sketch_stepdir::loop);
  TEST_ASSERT_TRUE(robot.started());
  const char* banner = bench.serial.take();
  assertHas(banner, "# robosim: channel 0 = base (stepper_open_loop)\n");
  assertHas(banner, "# robosim: channel 1 = shoulder (stepper_closed_loop)\n");
  assertHas(banner, "# robosim: ready\n");

  // HELLO is answered with the channel count, CAPABILITIES with the channels.
  bench.serial.send("HELLO", kHello);
  bench.serial.send("GET_CAPABILITIES");
  bench.run(2, sketch_stepdir::loop);
  const char* out = bench.serial.take();
  assertCrcs(out);
  assertHas(out, "\"t\":\"HELLO_ACK\",\"device\":\"robosim-easy\",\"board\":\"native\"");
  assertHas(out, "\"uid\":\"EASYTEST\",\"channels\":2");
  assertHas(out,
            "{\"ch\":0,\"motor\":[\"stepper_open_loop\"],\"encoder\":[\"step_count\"],"
            "\"control\":[\"position\",\"velocity\"],\"telemetry\":[\"pos\",\"vel\",\"err\","
            "\"out\"],\"max_rate_hz\":1000,\"gains\":[\"kp\",\"ki\",\"kd\",\"i_max\"]}");
  assertHas(out, "{\"ch\":1,\"motor\":[\"stepper_closed_loop\"],\"encoder\":[\"quadrature\"]");
  assertHas(out, "\"pid_tuning\"");
}

void test_stepdir_sketch_allocates_nothing() {
  static Bench bench;
  auto& robot = sketch_stepdir_heap::robot;
  bench.attach(robot);

  g_news = g_mallocs = 0;
  g_counting = true;
  sketch_stepdir_heap::setup();
  g_counting = false;
  TEST_ASSERT_EQUAL_MESSAGE(0, g_news, "operator new during setup()");
  TEST_ASSERT_EQUAL_MESSAGE(0, g_mallocs, "malloc during setup()");

  // A whole session after setup(): start, HELLO, configure, enable, move,
  // telemetry at 100 Hz, status, STOP. Nothing may touch the heap.
  g_counting = true;
  bench.run(5, sketch_stepdir_heap::loop);
  bench.serial.send("HELLO", kHello);
  bench.serial.send("GET_CAPABILITIES");
  bench.serial.send("CONFIGURE_JOINT",
                    configure("{\"type\":\"stepper_open_loop\",\"steps_per_rev\":200,"
                              "\"microsteps\":16}",
                              "{\"type\":\"step_count\"}"));
  bench.serial.send("SET_TELEMETRY", ",\"rate_hz\":100,\"fields\":[\"pos\",\"vel\"]");
  bench.serial.send("ENABLE", ",\"ch\":0");
  bench.run(5, sketch_stepdir_heap::loop);
  bench.serial.send("SET_POSITION", ",\"ch\":0,\"pos\":1.0");
  for (int i = 0; i < 20; ++i) {  // 2 s, the host's heartbeat every 100 ms
    bench.serial.send("HEARTBEAT");
    bench.run(100, sketch_stepdir_heap::loop);
  }
  bench.serial.send("GET_STATUS");
  bench.serial.send("STOP", ",\"mode\":\"disable\"");
  bench.run(5, sketch_stepdir_heap::loop);
  const float pos = robot.joint("base").position();
  g_counting = false;

  TEST_ASSERT_EQUAL_MESSAGE(0, g_news, "operator new after setup()");
  TEST_ASSERT_EQUAL_MESSAGE(0, g_mallocs, "malloc after setup()");
  const char* out = bench.serial.take();
  assertCrcs(out);
  assertHas(out, "\"t\":\"TELEMETRY\"");
  TEST_ASSERT_NULL_MESSAGE(strstr(out, "\"t\":\"NACK\""), "a NACK");
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 1.0f, pos);  // it really moved
  TEST_ASSERT_FALSE(robot.joint("base").enabled());
  if (!HEAP_COUNTS_MALLOC) TEST_MESSAGE("not glibc: only operator new was counted");
}

// ---- 01_ODriveCAN --------------------------------------------------------------------------

/// Without .currentLimit() the ODrive joint is there, but ENABLE is refused
/// and the NACK says what to add to the sketch. (Runs first: its robot is
/// destroyed at the end, which frees its slot of ODriveBus's pool of 2 for the
/// two 01_ODriveCAN robots.)
void test_odrive_without_current_limit_refuses_enable() {
  Bench bench;
  auto robot = std::make_unique<easy::Robot>();  // ~400 KB with its SimCanBus
  bench.attach(*robot);
  const easy::CanBus can = easy::CanBus::twai(5, 4);
  TEST_ASSERT_TRUE(robot->addJoint("j", easy::ODrive(can, 2)));
  TEST_ASSERT_TRUE(robot->begin());
  bench.serial.send("HELLO", kHello);
  bench.serial.send("ENABLE", ",\"ch\":0");
  bench.run(20, [&] { robot->update(); });
  const char* out = bench.serial.take();
  assertCrcs(out);
  const char* nack = strstr(out, "\"t\":\"NACK\"");
  TEST_ASSERT_NOT_NULL_MESSAGE(nack, out);
  assertHas(nack, "\"code\":\"CONFIG\"");
  assertHas(nack, "channel 0: current limit not set: add .currentLimit(amps) to ODrive()");
  TEST_ASSERT_FALSE(robot->joint("j").enabled());
}

/// Host messages wait until the ODrive has been heard (ENABLE needs its
/// heartbeat), at most 250 ms, and update() never blocks meanwhile.
void test_host_messages_wait_for_the_odrive_heartbeat() {
  Bench bench;
  auto robot = std::make_unique<easy::Robot>();
  bench.attach(*robot);
  const easy::CanBus can = easy::CanBus::twai(5, 4);
  TEST_ASSERT_TRUE(robot->addJoint("j", easy::ODrive(can, 2).currentLimit(3.0f)));
  TEST_ASSERT_TRUE(robot->begin());
  bench.serial.send("HELLO", kHello);
  bench.serial.send("ENABLE", ",\"ch\":0");
  bench.run(1, [&] { robot->update(); });  // starts: the ODrive not heard yet
  TEST_ASSERT_NULL_MESSAGE(strstr(bench.serial.take(), "HELLO_ACK"), "read before the drive");
  bench.run(20, [&] { robot->update(); });
  const char* out = bench.serial.take();
  assertHas(out, "\"t\":\"HELLO_ACK\"");
  TEST_ASSERT_NULL_MESSAGE(strstr(out, "\"t\":\"NACK\""), out);
  TEST_ASSERT_TRUE(robot->joint("j").enabled());
}

/// One ODriveChannel (on a SimCanBus with a SimODrive, on the PC), and the
/// sketch's node id is the one it drives: a profile with another is refused.
void test_odrive_sketch_hello_lists_one_odrive_channel() {
  static Bench bench;
  bench.attach(sketch_odrive::robot);
  sketch_odrive::setup();
  TEST_ASSERT_TRUE_MESSAGE(sketch_odrive::robot.ok(), sketch_odrive::robot.error());
  bench.serial.send("HELLO", kHello);
  bench.serial.send("GET_CAPABILITIES");
  bench.run(5, sketch_odrive::loop);
  const char* out = bench.serial.take();
  assertCrcs(out);
  assertHas(out, "# robosim: channel 0 = joint_1 (odrive_can)");
  assertHas(out, "\"channels\":1");
  assertHas(out, "{\"ch\":0,\"motor\":[\"odrive_can\"],\"encoder\":[\"odrive\"]");
  assertHas(out, "\"gains\":[\"pos_gain\",\"vel_gain\",\"vel_integrator_gain\"]");

  bench.serial.send("CONFIGURE_JOINT",
                    configure("{\"type\":\"odrive_can\",\"node_id\":3}", "{\"type\":\"odrive\"}"));
  bench.serial.send("CONFIGURE_JOINT",
                    configure("{\"type\":\"odrive_can\",\"node_id\":2}", "{\"type\":\"odrive\"}"));
  bench.run(5, sketch_odrive::loop);
  out = bench.serial.take();
  assertCrcs(out);
  const char* nack = strstr(out, "\"t\":\"NACK\"");
  TEST_ASSERT_NOT_NULL_MESSAGE(nack, out);
  assertHas(nack, "\"code\":\"CONFIG\"");
  TEST_ASSERT_NULL_MESSAGE(strstr(nack + 1, "\"t\":\"NACK\""), out);  // node 2 is accepted
  assertHas(out, "\"t\":\"ACK\"");
}

/// The sketch drives its SimODrive to a target, with no heap after setup().
void test_odrive_sketch_moves_and_allocates_nothing() {
  static Bench bench;
  auto& robot = sketch_odrive_heap::robot;
  bench.attach(robot);
  g_news = g_mallocs = 0;
  g_counting = true;
  sketch_odrive_heap::setup();
  bench.run(5, sketch_odrive_heap::loop);
  bench.serial.send("HELLO", kHello);
  bench.serial.send("ENABLE", ",\"ch\":0");
  bench.run(200, sketch_odrive_heap::loop);
  bench.serial.send("SET_POSITION", ",\"ch\":0,\"pos\":1.0");
  for (int i = 0; i < 30; ++i) {
    bench.serial.send("HEARTBEAT");
    bench.run(100, sketch_odrive_heap::loop);
  }
  const float pos = robot.joint("joint_1").position();
  const bool enabled = robot.joint("joint_1").enabled();
  g_counting = false;
  const char* out = bench.serial.take();
  assertCrcs(out);
  TEST_ASSERT_NULL_MESSAGE(strstr(out, "\"t\":\"NACK\""), out);
  TEST_ASSERT_EQUAL_MESSAGE(0, g_news, "operator new");
  TEST_ASSERT_EQUAL_MESSAGE(0, g_mallocs, "malloc");
  TEST_ASSERT_TRUE(enabled);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 1.0f, pos);
}

// ---- The API's rules --------------------------------------------------------------------

/// A robot with a joint missing doesn't start (the channels would shift), and
/// says why every 2 s on its serial port.
void test_a_bad_joint_stops_the_robot_from_starting() {
  static easy::Robot robot;
  static Bench bench;
  bench.attach(robot);
  TEST_ASSERT_TRUE(robot.addJoint("base", easy::StepDir(26, 27, 25)));
  TEST_ASSERT_FALSE(robot.addJoint("arm", easy::StepDir(-1, 27)));
  TEST_ASSERT_TRUE(robot.addJoint("wrist", easy::StepDir(4, 5)));  // fine, but too late
  TEST_ASSERT_FALSE(robot.begin());  // false: not ok()
  TEST_ASSERT_FALSE(robot.ok());
  TEST_ASSERT_EQUAL_STRING("joint \"arm\": StepDir: STEP and DIR pins are needed", robot.error());
  bench.serial.send("HELLO", kHello);
  bench.run(1, [] { robot.update(); });
  TEST_ASSERT_FALSE(robot.started());
  TEST_ASSERT_EQUAL_STRING(
      "# robosim: not started: joint \"arm\": StepDir: STEP and DIR pins are needed\n",
      bench.serial.take());
  bench.run(1999, [] { robot.update(); });
  TEST_ASSERT_EQUAL_STRING("", bench.serial.take());  // once per 2 s
  bench.run(1, [] { robot.update(); });
  assertHas(bench.serial.take(), "# robosim: not started:");
}

void test_add_joint_refusals() {
  static easy::Robot robot;
  using easy::PwmHBridge;
  using easy::Quadrature;
  using easy::StepDir;
  // One robot per refusal: error() keeps the first reason.
  TEST_ASSERT_FALSE(robot.addJoint("", StepDir(1, 2)));
  TEST_ASSERT_EQUAL_STRING("addJoint() needs a name, e.g. addJoint(\"base\", ...)", robot.error());

  static easy::Robot r2;
  TEST_ASSERT_TRUE(r2.addJoint("a", StepDir(1, 2)));
  TEST_ASSERT_FALSE(r2.addJoint("a", StepDir(3, 4)));
  TEST_ASSERT_EQUAL_STRING("joint \"a\": two joints with this name", r2.error());

  static easy::Robot r3;
  TEST_ASSERT_FALSE(r3.addJoint("a", StepDir(1, 2, 1)));
  TEST_ASSERT_EQUAL_STRING("joint \"a\": the same pin is used twice", r3.error());

  static easy::Robot r4;
  TEST_ASSERT_FALSE(r4.addJoint("a", StepDir(1, 2).microsteps(3)));
  TEST_ASSERT_EQUAL_STRING("joint \"a\": StepDir: microsteps must be 1, 2, 4 ... 256", r4.error());

  static easy::Robot r5;
  TEST_ASSERT_FALSE(r5.addJoint("a", PwmHBridge(1, 2), Quadrature(3, 4, 0)));
  TEST_ASSERT_EQUAL_STRING("joint \"a\": Quadrature: counts per turn must be 1 to 16777216",
                           r5.error());

  static easy::Robot r6;
  for (size_t i = 0; i < easy::Robot::kMaxJoints; ++i) {
    static const char* const names[] = {"j0", "j1", "j2", "j3", "j4", "j5", "j6", "j7"};
    const int pin = static_cast<int>(2 * i);
    TEST_ASSERT_TRUE(r6.addJoint(names[i], StepDir(pin, pin + 1)));
  }
  TEST_ASSERT_FALSE(r6.addJoint("one_more", StepDir(40, 41)));
  TEST_ASSERT_EQUAL_STRING("joint \"one_more\": too many joints (ROBOSIM_MAX_CHANNELS)",
                           r6.error());

  static easy::Robot r7;
  TEST_ASSERT_FALSE(r7.addJoint("a", easy::ODrive(easy::CanBus::mcp2515(-1), 2)));
  TEST_ASSERT_EQUAL_STRING("joint \"a\": CanBus: a pin, the bit rate or the crystal is missing",
                           r7.error());

  static easy::Robot r8;
  const easy::CanBus can = easy::CanBus::twai(5, 4);
  TEST_ASSERT_FALSE(r8.addJoint("a", easy::ODrive(can, 2).currentLimit(0.0f)));
  TEST_ASSERT_EQUAL_STRING("joint \"a\": ODrive: currentLimit() must be a current above 0 A",
                           r8.error());
}

/// begin() before addJoint() works too (DCLabRobot's order): nothing runs
/// before the first update(). After it, addJoint() is refused.
void test_begin_first_then_add_joints() {
  static easy::Robot robot;
  static Bench bench;
  bench.attach(robot);
  TEST_ASSERT_TRUE(robot.begin());
  TEST_ASSERT_TRUE(
      robot.addJoint("dc", easy::PwmHBridge(18, 19).in2(21), easy::Quadrature(32, 33, 1320)));
  bench.serial.send("HELLO", kHello);
  bench.serial.send("GET_CAPABILITIES");
  bench.run(2, [] { robot.update(); });
  TEST_ASSERT_TRUE(robot.started());
  const char* out = bench.serial.take();
  assertHas(out, "\"channels\":1");
  assertHas(out, "{\"ch\":0,\"motor\":[\"dc\"],\"encoder\":[\"quadrature\"]");
  TEST_ASSERT_FALSE(robot.addJoint("late", easy::StepDir(1, 2)));
  TEST_ASSERT_EQUAL_STRING(
      "joint \"late\": addJoint() after the robot started: call it in setup()", robot.error());
}

void test_update_without_begin_or_joints() {
  static easy::Robot no_begin;
  TEST_ASSERT_TRUE(no_begin.addJoint("a", easy::StepDir(1, 2)));
  no_begin.update();
  TEST_ASSERT_EQUAL_STRING("call robot.begin() in setup()", no_begin.error());

  static easy::Robot no_joints;
  static Bench bench;
  bench.attach(no_joints);
  TEST_ASSERT_TRUE(no_joints.begin());
  no_joints.update();
  TEST_ASSERT_EQUAL_STRING("no joints: call robot.addJoint() in setup()", no_joints.error());
  assertHas(bench.serial.take(), "# robosim: not started: no joints");
}

/// CONFIGURE_JOINT's driver settings: the keys of each kind, checked as the
/// esp32 port's ClosedLoopStepperSettings checks them.
void test_configure_joint_driver_settings() {
  using easy::detail::kDcQuadrature;
  using easy::detail::kStepperClosedLoop;
  using easy::detail::kStepperOpenLoop;
  using easy::detail::parseSettings;
  easy::detail::SettingsRequest r;

  TEST_ASSERT_TRUE(parseSettings(kStepperClosedLoop,
                                 "{\"type\":\"stepper_closed_loop\",\"steps_per_rev\":400,"
                                 "\"microsteps\":8}",
                                 "{\"type\":\"quadrature\",\"cpr\":4096}", &r));
  TEST_ASSERT_TRUE(r.has_steps_per_rev && r.has_microsteps && r.has_cpr);
  TEST_ASSERT_EQUAL(400, r.steps_per_rev);
  TEST_ASSERT_EQUAL(8, r.microsteps);
  TEST_ASSERT_EQUAL(4096, r.cpr);

  TEST_ASSERT_TRUE(parseSettings(kStepperOpenLoop, "", "", &r));  // all optional
  TEST_ASSERT_FALSE(r.has_steps_per_rev || r.has_microsteps || r.has_cpr);
  TEST_ASSERT_TRUE(
      parseSettings(kStepperOpenLoop, "{\"type\":null}", "{\"type\":\"step_count\"}", &r));

  // Refused: another type, an unknown key, a key this kind doesn't take, a bad value.
  TEST_ASSERT_FALSE(parseSettings(kStepperOpenLoop, "{\"type\":\"dc\"}", "", &r));
  TEST_ASSERT_FALSE(parseSettings(kStepperOpenLoop, "{\"microstep\":16}", "", &r));
  TEST_ASSERT_FALSE(parseSettings(kStepperOpenLoop, "", "{\"cpr\":4000}", &r));
  TEST_ASSERT_FALSE(parseSettings(kDcQuadrature, "{\"steps_per_rev\":200}", "", &r));
  TEST_ASSERT_FALSE(parseSettings(kStepperClosedLoop, "{\"microsteps\":12}", "", &r));
  TEST_ASSERT_FALSE(parseSettings(kStepperClosedLoop, "{\"microsteps\":512}", "", &r));
  TEST_ASSERT_FALSE(parseSettings(kStepperClosedLoop, "{\"steps_per_rev\":1.5}", "", &r));
  TEST_ASSERT_FALSE(parseSettings(kDcQuadrature, "", "{\"cpr\":0}", &r));
  TEST_ASSERT_TRUE(parseSettings(kDcQuadrature, "{\"type\":\"dc\"}", "{\"cpr\":1320}", &r));

  // Through the device: ACK, then NACK CONFIG for a wrong type and while enabled.
  static easy::Robot robot;
  static Bench bench;
  bench.attach(robot);
  TEST_ASSERT_TRUE(robot.addJoint("base", easy::StepDir(26, 27, 25)));
  TEST_ASSERT_TRUE(robot.begin());
  bench.serial.send("HELLO", kHello);
  bench.serial.send("CONFIGURE_JOINT",
                    configure("{\"type\":\"stepper_open_loop\",\"steps_per_rev\":400}", "{}"));
  bench.serial.send("CONFIGURE_JOINT",
                    configure("{\"type\":\"stepper_open_loop\",\"microstep\":8}", "{}"));
  bench.serial.send("ENABLE", ",\"ch\":0");
  bench.serial.send("CONFIGURE_JOINT", configure("{\"type\":\"stepper_open_loop\"}", "{}"));
  bench.run(3, [] { robot.update(); });
  const char* out = bench.serial.take();
  assertCrcs(out);
  assertHas(out, "\"re\":2,\"t\":\"ACK\"");
  assertHas(out, "\"re\":3,\"t\":\"NACK\",\"code\":\"CONFIG\"");
  assertHas(out, "\"re\":4,\"t\":\"ACK\"");
  assertHas(out, "\"re\":5,\"t\":\"NACK\",\"code\":\"CONFIG\"");
  TEST_ASSERT_TRUE(robot.joint(0).enabled());
  TEST_ASSERT_EQUAL_STRING("", robot.joint(0).fault());
}

/// The open-loop stepper's encoder: the steps sent, at the motor shaft.
void test_step_count_encoder() {
  struct Motor {
    int32_t steps = 0;
    float per_rad = 3200.0f / kTwoPi;  // 200 steps × 16 microsteps per turn
    int32_t stepCount() const { return steps; }
    float stepsPerRad() const { return per_rad; }
  } motor;
  easy::StepCountEncoder<Motor> enc(motor);
  TEST_ASSERT_TRUE(enc.begin());
  TEST_ASSERT_TRUE(enc.healthy());
  motor.steps = 1600;  // half a turn
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, kTwoPi / 2.0f, enc.position());
  TEST_ASSERT_EQUAL(1600, enc.readCounts());
  for (int i = 0; i < 100; ++i) {  // 32 steps per ms: 10 turns/s, 62.8 rad/s
    motor.steps += 32;
    enc.update(0.001f);
  }
  TEST_ASSERT_FLOAT_WITHIN(0.1f, 32.0f / (3200.0f / kTwoPi) / 0.001f, enc.velocity());
  motor.steps = INT32_MIN + 5;  // the count wraps: the velocity doesn't jump
  enc.begin();
  motor.steps = INT32_MAX;  // 6 steps back, across the wrap
  enc.update(0.001f);
  TEST_ASSERT_TRUE(enc.velocity() < 0.0f);
  TEST_ASSERT_TRUE(enc.velocity() > -10.0f);
}

/// Joint reads go through the board lock and are 0 before the start.
void test_joint_reads() {
  static easy::Robot robot;
  static Bench bench;
  bench.attach(robot);
  TEST_ASSERT_TRUE(robot.addJoint("base", easy::StepDir(26, 27, 25)));
  TEST_ASSERT_EQUAL_FLOAT(0.0f, robot.joint(0).position());
  TEST_ASSERT_FALSE(robot.joint(0).enabled());
  TEST_ASSERT_EQUAL_FLOAT(0.0f, robot.joint("nope").velocity());
  TEST_ASSERT_EQUAL_STRING("", robot.joint("nope").fault());
  TEST_ASSERT_TRUE(robot.begin());
  bench.serial.send("HELLO", kHello);
  bench.serial.send("ENABLE", ",\"ch\":0");
  bench.serial.send("SET_VELOCITY", ",\"ch\":0,\"vel\":1.0");
  for (int i = 0; i < 5; ++i) {
    bench.run(100, [] { robot.update(); });
    bench.serial.send("HEARTBEAT");
  }
  TEST_ASSERT_TRUE(robot.joint(0).enabled());
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 1.0f, robot.joint(0).velocity());
  TEST_ASSERT_FLOAT_WITHIN(0.01f, robot.joint(0).position() * 57.29578f,
                           robot.joint(0).positionDegrees());
  // No heartbeat for longer than watchdog_ms: WATCHDOG latched, read as its code.
  bench.run(400, [] { robot.update(); });
  TEST_ASSERT_EQUAL_STRING("WATCHDOG", robot.joint(0).fault());
}

// ---- Phase 7: servos, magnetic encoders, joint encoders, encoder-only joints ---------------

/// The servo driver's rules, without a board: pulses, clamping, park, settings.
void test_servo_motor_pulses() {
  struct Recorder : ServoMotorBase {
    explicit Recorder(const ServoSettings& s) : ServoMotorBase(s) { setReady(true); }
    int writes = 0;
    int stops = 0;
    uint16_t last = 0;
    void writePulse(uint16_t us) override {
      ++writes;
      last = us;
    }
    void stopPulses() override {
      ++stops;
      last = 0;
    }
    void kill() { setReady(false); }
  };
  ServoSettings s;
  s.min_us = 500;
  s.max_us = 2500;
  s.range = kTwoPi / 2.0f;  // 180 degrees
  s.park = 0.25f;
  Recorder servo(s);
  TEST_ASSERT_TRUE(servo.capabilities().position_output);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, kTwoPi / 4.0f, servo.capabilities().max_output);
  TEST_ASSERT_EQUAL(1500, servo.pulseFor(0.0f));
  TEST_ASSERT_EQUAL(2500, servo.pulseFor(kTwoPi / 4.0f));
  TEST_ASSERT_EQUAL(500, servo.pulseFor(-10.0f));  // clamped to the travel

  servo.setOutput(1.0f);  // disabled: nothing is sent
  TEST_ASSERT_EQUAL(0, servo.writes);
  TEST_ASSERT_EQUAL(0, servo.pulseUs());
  servo.enable();  // pulses start, at the park angle
  TEST_ASSERT_EQUAL(1, servo.writes);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.25f, servo.angle());
  TEST_ASSERT_EQUAL(servo.pulseFor(0.25f), servo.last);
  servo.setOutput(5.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, kTwoPi / 4.0f, servo.angle());
  TEST_ASSERT_EQUAL(2500, servo.last);
  servo.setOutput(NAN);  // ignored
  TEST_ASSERT_EQUAL(2500, servo.last);
  TEST_ASSERT_FALSE(servo.setSettings(s));  // not while enabled
  servo.disable();
  TEST_ASSERT_EQUAL(1, servo.stops);
  TEST_ASSERT_EQUAL(0, servo.pulseUs());
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, kTwoPi / 4.0f, servo.angle());  // the last command stays

  ServoSettings bad = s;
  bad.park = 2.0f;  // outside +-90 degrees
  TEST_ASSERT_FALSE(servo.setSettings(bad));
  bad = s;
  bad.min_us = 2500;  // min not below max
  TEST_ASSERT_FALSE(servo.setSettings(bad));
  bad = s;
  bad.max_us = 3000;  // too long a pulse
  TEST_ASSERT_FALSE(servo.setSettings(bad));
  s.park = -0.5f;
  TEST_ASSERT_TRUE(servo.setSettings(s));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, -0.5f, servo.angle());

  Recorder dead(s);  // a driver whose hardware didn't start never pulses
  dead.kill();
  dead.enable();
  TEST_ASSERT_EQUAL(0, dead.writes);
  TEST_ASSERT_FALSE(dead.enabled());
}

/// Turn counting, velocity and health of an absolute encoder, and the two
/// sensors' reply formats.
void test_absolute_encoder() {
  struct Fake : AbsoluteEncoderBase {
    Fake(bool invert) : AbsoluteEncoderBase(4096, invert) {}
    uint16_t raw = 1024;  // a quarter turn
    bool ok = true;
    bool startHardware() override { return true; }
    bool readRaw(uint16_t* out) override {
      *out = raw;
      return ok;
    }
  };
  Fake enc(false);
  TEST_ASSERT_FALSE(enc.healthy());  // before begin()
  TEST_ASSERT_TRUE(enc.begin());
  TEST_ASSERT_TRUE(enc.healthy());
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, kTwoPi / 4.0f, enc.position());  // absolute at start
  // Forward through 4095 -> 0: 1.5 turns in steps of 64 counts per ms.
  for (int i = 0; i < 96; ++i) {
    enc.raw = static_cast<uint16_t>((enc.raw + 64) % 4096);
    enc.update(0.001f);
  }
  TEST_ASSERT_EQUAL(1024 + 96 * 64, enc.readCounts());
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 64.0f / 4096.0f * kTwoPi / 0.001f, enc.velocity());
  // Back past 0 the other way.
  for (int i = 0; i < 200; ++i) {
    enc.raw = static_cast<uint16_t>((enc.raw + 4096 - 64) % 4096);
    enc.update(0.001f);
  }
  TEST_ASSERT_EQUAL(1024 + 96 * 64 - 200 * 64, enc.readCounts());
  TEST_ASSERT_TRUE(enc.velocity() < 0.0f);
  // Failed readings: two are tolerated, the third makes it unhealthy; the
  // position holds; good readings bring it back.
  const int32_t held = enc.readCounts();
  enc.ok = false;
  enc.update(0.001f);
  enc.update(0.001f);
  TEST_ASSERT_TRUE(enc.healthy());
  enc.update(0.001f);
  TEST_ASSERT_FALSE(enc.healthy());
  TEST_ASSERT_EQUAL(held, enc.readCounts());
  enc.ok = true;
  enc.update(0.001f);
  TEST_ASSERT_TRUE(enc.healthy());

  Fake reversed(true);
  TEST_ASSERT_TRUE(reversed.begin());
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -kTwoPi / 4.0f, reversed.position());
  Fake silent(false);
  silent.ok = false;
  TEST_ASSERT_FALSE(silent.begin());  // no answer: begin() says so
  TEST_ASSERT_FALSE(silent.healthy());

  uint16_t angle = 0;
  TEST_ASSERT_TRUE(magnetic::as5047Decode(0x1234 | 0x8000, &angle));  // parity bit set: even
  TEST_ASSERT_EQUAL_HEX16(0x1234, angle);
  TEST_ASSERT_FALSE(magnetic::as5047Decode(0x1234, &angle));           // odd parity
  TEST_ASSERT_FALSE(magnetic::as5047Decode(0x4000 | 0x1234, &angle));  // the error flag (and parity even)
  TEST_ASSERT_TRUE(magnetic::as5600Decode(0x20, 0x0A, 0xBC, &angle));
  TEST_ASSERT_EQUAL(0xABC, angle);
  TEST_ASSERT_FALSE(magnetic::as5600Decode(0x00, 0x0A, 0xBC, &angle));  // no magnet
}

/// 04_RCServo: CAPABILITIES, the servo's CONFIGURE_JOINT settings, the park
/// angle at ENABLE, a move; and no heap.
void test_servo_sketch() {
  static Bench bench;
  auto& robot = sketch_servo::robot;
  bench.attach(robot);
  g_news = g_mallocs = 0;
  g_counting = true;
  sketch_servo::setup();
  bench.run(1, sketch_servo::loop);
  g_counting = false;
  TEST_ASSERT_TRUE_MESSAGE(robot.ok(), robot.error());
  TEST_ASSERT_EQUAL_MESSAGE(0, g_news + g_mallocs, "heap during setup()");
  assertHas(bench.serial.take(), "# robosim: channel 0 = gripper (rc_servo)\n");

  g_counting = true;
  bench.serial.send("HELLO", kHello);
  bench.serial.send("GET_CAPABILITIES");
  bench.run(2, sketch_servo::loop);
  const char* out = bench.serial.take();
  assertCrcs(out);
  assertHas(out,
            "{\"ch\":0,\"motor\":[\"rc_servo\"],\"encoder\":[\"commanded\"],"
            "\"control\":[\"position\",\"velocity\"],\"telemetry\":[\"pos\",\"vel\",\"err\","
            "\"out\"],\"max_rate_hz\":1000}");  // no gains: the servo has its own loop
#if ROBOSIM_GET_GAINS
  assertHas(out, "\"get_gains\"");
#endif
#if ROBOSIM_TEST_MOVE
  assertHas(out, "\"test_move\"");
#endif

  // The servo's settings: 500-2500 us over 180 degrees, park at 0.5 rad.
  // A park outside the travel or a typo is refused.
  bench.serial.send("CONFIGURE_JOINT",
                    configure("{\"type\":\"rc_servo\",\"min_us\":500,\"max_us\":2500,"
                              "\"range\":3.14159,\"park\":0.5}",
                              "{\"type\":\"commanded\"}"));
  bench.serial.send("CONFIGURE_JOINT", configure("{\"type\":\"rc_servo\",\"park\":2.0}", "{}"));
  bench.serial.send("CONFIGURE_JOINT", configure("{\"type\":\"rc_servo\",\"min\":500}", "{}"));
  bench.serial.send("ENABLE", ",\"ch\":0");
  bench.run(5, sketch_servo::loop);
  out = bench.serial.take();
  assertHas(out, "\"re\":3,\"t\":\"ACK\"");
  assertHas(out, "\"re\":4,\"t\":\"NACK\",\"code\":\"CONFIG\"");
  assertHas(out, "\"re\":5,\"t\":\"NACK\",\"code\":\"CONFIG\"");
  assertHas(out, "\"re\":6,\"t\":\"ACK\"");
  TEST_ASSERT_TRUE(robot.joint(0).enabled());
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.5f, robot.joint(0).position());  // jumped to park

  bench.serial.send("SET_POSITION", ",\"ch\":0,\"pos\":-1.0");
  for (int i = 0; i < 10; ++i) {
    bench.serial.send("HEARTBEAT");
    bench.run(100, sketch_servo::loop);
  }
  const float pos = robot.joint(0).position();
  bench.serial.send("STOP", ",\"mode\":\"disable\"");
  bench.run(5, sketch_servo::loop);
  g_counting = false;
  out = bench.serial.take();
  TEST_ASSERT_NULL_MESSAGE(strstr(out, "\"t\":\"NACK\""), out);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -1.0f, pos);
  TEST_ASSERT_FALSE(robot.joint(0).enabled());
  TEST_ASSERT_EQUAL_MESSAGE(0, g_news + g_mallocs, "heap after setup()");
}

/// A joint encoder (.jointEncoder) and the PID's choice (.pidFollows), and
/// what CAPABILITIES says about them.
void test_joint_encoder_and_pid_follows() {
  static easy::Robot robot;
  static Bench bench;
  bench.attach(robot);
  TEST_ASSERT_TRUE(robot.addJoint("base", easy::StepDir(26, 27, 25), easy::As5047(5))
                       .jointEncoder(easy::As5600())
                       .pidFollows(easy::JOINT_ENCODER));
  TEST_ASSERT_TRUE(robot.addJoint("arm", easy::PwmHBridge::inIn(18, 19).frequency(20000),
                                  easy::Quadrature(32, 33, 1320))
                       .jointEncoder(easy::Quadrature(34, 35, 4000)));
  TEST_ASSERT_TRUE(robot.addEncoder("wheel", easy::As5600()));
  TEST_ASSERT_TRUE_MESSAGE(robot.ok(), robot.error());
  TEST_ASSERT_TRUE(robot.begin());
  bench.serial.send("HELLO", kHello);
  bench.serial.send("GET_CAPABILITIES");
  bench.run(2, [] { robot.update(); });
  const char* out = bench.serial.take();
  assertCrcs(out);
  assertHas(out, "{\"ch\":0,\"motor\":[\"stepper_closed_loop\"],\"encoder\":[\"as5047_spi\"]");
  assertHas(out, "\"encoder2\":[\"as5600\"]");
  assertHas(out, "{\"ch\":1,\"motor\":[\"dc\"],\"encoder\":[\"quadrature\"]");
  assertHas(out, "\"encoder2\":[\"quadrature\"]");
  assertHas(out, "\"telemetry\":[\"pos\",\"vel\",\"err\",\"out\",\"pos2\"]");
  assertHas(out,
            "{\"ch\":2,\"motor\":[\"none\"],\"encoder\":[\"as5600\"],\"control\":[],"
            "\"telemetry\":[\"pos\",\"vel\"],\"max_rate_hz\":1000}");
  assertHas(out, "\"dual_encoder\"");

  // The magnetic encoder reads the simulated shaft through its raw angle:
  // a move of 4 rad (more than half a turn) is counted across the wrap.
  bench.serial.send("CONFIGURE_JOINT",
                    configure("{\"type\":\"stepper_closed_loop\"}", "{\"type\":\"as5047_spi\"}"));
  bench.serial.send("ENABLE", ",\"ch\":0");
  bench.serial.send("SET_POSITION", ",\"ch\":0,\"pos\":2.5");
  for (int i = 0; i < 20; ++i) {
    bench.serial.send("HEARTBEAT");
    bench.run(100, [] { robot.update(); });
  }
  out = bench.serial.take();
  TEST_ASSERT_NULL_MESSAGE(strstr(out, "\"t\":\"NACK\""), out);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.5f, robot.joint(0).position());
  TEST_ASSERT_EQUAL_STRING("", robot.joint(0).fault());

  // The encoder-only joint can't be enabled.
  bench.serial.send("ENABLE", ",\"ch\":2");
  bench.run(2, [] { robot.update(); });
  assertHas(bench.serial.take(), "\"t\":\"NACK\",\"code\":\"NO_MOTOR\"");
  TEST_ASSERT_FALSE(robot.joint("wheel").enabled());
}

void test_phase7_refusals() {
  using easy::As5047;
  using easy::As5600;
  using easy::PwmHBridge;
  using easy::Quadrature;
  using easy::Servo;
  using easy::StepDir;

  static easy::Robot r1;
  TEST_ASSERT_FALSE(r1.addJoint("a", StepDir(1, 2), As5600()).pidFollows(easy::JOINT_ENCODER));
  TEST_ASSERT_EQUAL_STRING("joint \"a\": pidFollows(JOINT_ENCODER) needs .jointEncoder(...) first",
                           r1.error());
  static easy::Robot r2;
  TEST_ASSERT_FALSE(
      r2.addJoint("a", StepDir(1, 2)).jointEncoder(As5600()).jointEncoder(As5047(4)));
  TEST_ASSERT_EQUAL_STRING("joint \"a\": jointEncoder(): the joint has one already", r2.error());
  static easy::Robot r3;
  TEST_ASSERT_FALSE(r3.addJoint("g", Servo(13, 500, 2500, 180)).pidFollows(easy::MOTOR_ENCODER));
  TEST_ASSERT_EQUAL_STRING("joint \"g\": pidFollows(): only for a stepper or DC motor joint",
                           r3.error());
  static easy::Robot r4;
  const easy::CanBus can = easy::CanBus::twai(5, 4);
  // An ODrive joint takes one too, after addJoint() or on the driver (as the
  // hardware setup writes sketches), and so does a stepper.
  TEST_ASSERT_TRUE(r4.addJoint("o", easy::ODrive(can, 2).currentLimit(3.0f)).jointEncoder(As5600()));
  TEST_ASSERT_TRUE(
      r4.addJoint("p", easy::ODrive(can, 3).currentLimit(3.0f).jointEncoder(As5047(4))));
  TEST_ASSERT_TRUE(r4.addJoint("q", StepDir(1, 2).jointEncoder(As5600()), Quadrature(6, 7, 4000)));
  TEST_ASSERT_FALSE(  // two joint encoders: on the driver and after addJoint()
      r4.addJoint("r", StepDir(8, 9).jointEncoder(As5600()), Quadrature(10, 11, 4000))
          .jointEncoder(As5047(12)));
  static easy::Robot r5;
  TEST_ASSERT_FALSE(r5.addJoint("s", Servo(13, 500, 2500, 180).park(100)));
  TEST_ASSERT_EQUAL_STRING("joint \"s\": Servo: park() must be within the travel (+-range/2)",
                           r5.error());
  static easy::Robot r6;
  TEST_ASSERT_FALSE(r6.addJoint("s", Servo(13, 2000, 1000, 90)));
  TEST_ASSERT_EQUAL_STRING("joint \"s\": Servo: pulses must be 400 to 2600 us, min below max",
                           r6.error());
  static easy::Robot r7;
  TEST_ASSERT_FALSE(r7.addJoint("d", PwmHBridge::inIn(18, 19).in2(21), Quadrature(1, 2, 100)));
  TEST_ASSERT_EQUAL_STRING("joint \"d\": PwmHBridge::inIn already has IN2: no .in2()", r7.error());
  static easy::Robot r8;
  TEST_ASSERT_FALSE(r8.addJoint("d", PwmHBridge::inIn(18, 19).frequency(50), As5600()));
  TEST_ASSERT_EQUAL_STRING("joint \"d\": PwmHBridge: frequency must be 100 to 40000 Hz",
                           r8.error());
  static easy::Robot r9;
  TEST_ASSERT_FALSE(r9.addJoint("d", PwmHBridge(18, 19), As5047(18)));
  TEST_ASSERT_EQUAL_STRING("joint \"d\": the same pin is used twice", r9.error());
  static easy::Robot r10;
  TEST_ASSERT_FALSE(r10.addEncoder("w", As5047(-1)));
  TEST_ASSERT_EQUAL_STRING("joint \"w\": As5047: its CS pin is needed", r10.error());
  static easy::Robot r11;
  TEST_ASSERT_FALSE(r11.addJoint("a", StepDir(1, 2)).jointEncoder(Quadrature(3, 3, 100)));
  TEST_ASSERT_EQUAL_STRING("joint \"a\": the same pin is used twice", r11.error());

  // The settings parser: the servo's keys, the encoder-only kind's.
  easy::detail::SettingsRequest r;
  using easy::detail::parseSettings;
  TEST_ASSERT_TRUE(parseSettings(easy::detail::kServo,
                                 "{\"type\":\"rc_servo\",\"min_us\":600,\"max_us\":2400,"
                                 "\"range\":3,\"park\":-0.2}",
                                 "{\"type\":\"commanded\"}", &r));
  TEST_ASSERT_TRUE(r.has_min_us && r.has_max_us && r.has_range && r.has_park);
  TEST_ASSERT_EQUAL(600, r.min_us);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 3.0f, r.range);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, -0.2f, r.park);
  TEST_ASSERT_FALSE(parseSettings(easy::detail::kServo, "{\"min_us\":100}", "", &r));
  TEST_ASSERT_FALSE(parseSettings(easy::detail::kServo, "{\"range\":0}", "", &r));
  TEST_ASSERT_FALSE(parseSettings(easy::detail::kServo, "{\"min_us\":1000.5}", "", &r));
  TEST_ASSERT_FALSE(parseSettings(easy::detail::kServo, "", "{\"type\":\"quadrature\"}", &r));
  TEST_ASSERT_FALSE(parseSettings(easy::detail::kDcQuadrature, "{\"park\":0}", "", &r));
  const auto& only = easy::detail::encoderOnlyKind(easy::EncoderSpec::Kind::Quadrature);
  TEST_ASSERT_TRUE(
      parseSettings(only, "{\"type\":\"none\"}", "{\"type\":\"quadrature\",\"cpr\":2000}", &r));
  TEST_ASSERT_FALSE(parseSettings(only, "{\"type\":\"dc\"}", "", &r));
  const auto& as5600 = easy::detail::dcKind(easy::EncoderSpec::Kind::As5600);
  TEST_ASSERT_TRUE(parseSettings(as5600, "{\"type\":\"dc\"}", "{\"type\":\"as5600\"}", &r));
  TEST_ASSERT_FALSE(parseSettings(as5600, "", "{\"cpr\":4096}", &r));  // nothing to set
}

}  // namespace

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_the_heap_counter_counts);
  RUN_TEST(test_stepdir_sketch_allocates_nothing);
  RUN_TEST(test_stepdir_sketch_builds_the_channels);
  RUN_TEST(test_odrive_without_current_limit_refuses_enable);
  RUN_TEST(test_host_messages_wait_for_the_odrive_heartbeat);
  RUN_TEST(test_odrive_sketch_hello_lists_one_odrive_channel);
  RUN_TEST(test_odrive_sketch_moves_and_allocates_nothing);
  RUN_TEST(test_a_bad_joint_stops_the_robot_from_starting);
  RUN_TEST(test_add_joint_refusals);
  RUN_TEST(test_begin_first_then_add_joints);
  RUN_TEST(test_update_without_begin_or_joints);
  RUN_TEST(test_configure_joint_driver_settings);
  RUN_TEST(test_step_count_encoder);
  RUN_TEST(test_joint_reads);
  RUN_TEST(test_servo_motor_pulses);
  RUN_TEST(test_absolute_encoder);
  RUN_TEST(test_servo_sketch);
  RUN_TEST(test_joint_encoder_and_pid_follows);
  RUN_TEST(test_phase7_refusals);
  return UNITY_END();
}
