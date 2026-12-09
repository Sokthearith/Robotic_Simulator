// Robot: the simple API's one object (ADR-0015, docs/ARDUINO_API.md). A thin
// builder over RoboSimDevice: it turns driver descriptions (Drivers.h) into
// channels, starts the device, and runs it.
//
//     #include <RoboSim.h>
//
//     void setup() {
//       robot.addJoint("base", StepDir(26, 27, 25));   // channel 0
//       robot.begin();                                 // USB serial, 921600 baud
//     }
//     void loop() { robot.update(); }
//
// The sketch only says which drivers and pins each joint has. The gear ratio,
// the limits, the PID gains and the joint's direction live in the robot file
// and the hardware profile on the computer, and come in CONFIGURE_JOINT.
// Joints are channels in addJoint() order: the first is channel 0.
//
// Lifecycle:
// 1. setup(): addJoint() for every joint (each driver is built at once in a
//    fixed slot, with its outputs off), then begin() or beginWiFi(). Either
//    order works: nothing runs yet.
// 2. The first update() starts the device: the channels, the protocol and the
//    1 kHz control loop (an ESP32 task; on the PC, inside update()).
// 3. loop(): update() as often as possible (no long delay()). It answers the
//    computer, runs the watchdog, reports faults and streams telemetry.
//
// If a joint couldn't be built (a pin that can't be used, too many joints...)
// the robot does NOT start: a robot with a joint missing would shift the
// channel numbers and move the wrong motor. It prints the reason as a debug
// line instead ("# robosim: ..." on the serial port) every 2 s, and error()
// returns it.
//
// Memory: no heap at all. Everything lives in the object (the device's
// ~38 KB, ROBOSIM_MAX_CHANNELS joint slots of ROBOSIM_EASY_JOINT_BYTES,
// ROBOSIM_EASY_MAX_CAN_BUSES bus slots). The global `robot` of RoboSim.h is
// static storage. (A Wi-Fi stack allocates for its own buffers; that is the
// core's, not this library's.)
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "../device/Device.h"
#include "Backend.h"
#include "Drivers.h"
#include "Platform.h"

#if defined(ARDUINO)
#include <Arduino.h>
#endif

namespace robosim {
namespace easy {

class Robot;

namespace detail {

/// An ITransport over any Arduino-Stream-like object (HardwareSerial,
/// HWCDC, a test double): available(), read(), write(buf, len).
class StreamLink : public ITransport {
 public:
  template <typename S>
  void bind(S& stream) {
    stream_ = &stream;
    available_ = [](void* s) { return static_cast<int>(static_cast<S*>(s)->available()); };
    read_ = [](void* s) { return static_cast<int>(static_cast<S*>(s)->read()); };
    write_ = [](void* s, const uint8_t* data, size_t length) {
      return static_cast<size_t>(static_cast<S*>(s)->write(data, length));
    };
  }
  bool bound() const { return stream_ != nullptr; }

  int available() override { return stream_ ? available_(stream_) : 0; }
  int read() override { return stream_ ? read_(stream_) : -1; }
  size_t write(const uint8_t* data, size_t length) override {
    return stream_ ? write_(stream_, data, length) : 0;
  }

 private:
  void* stream_ = nullptr;
  int (*available_)(void*) = nullptr;
  int (*read_)(void*) = nullptr;
  size_t (*write_)(void*, const uint8_t*, size_t) = nullptr;
};

/// ESP32 HardwareSerial: bigger buffers before begin(), as the board apps do
/// (several 512-byte lines between two polls). Other streams: nothing.
template <typename S>
auto growBuffers(S& s, int) -> decltype(s.setRxBufferSize(4096), s.setTxBufferSize(4096), void()) {
  s.setRxBufferSize(4096);
  s.setTxBufferSize(4096);
}
template <typename S>
void growBuffers(S&, long) {}

}  // namespace detail

/// Read access to one joint, from your own code: robot.joint(0).position().
/// Values are the channel's, at the motor shaft (rad, rad/s): the gear ratio
/// is applied on the computer. Before the robot starts they are 0.
class Joint {
 public:
  /// The name given to addJoint(); "" for a joint that doesn't exist.
  const char* name() const { return name_; }
  /// Its channel number (addJoint() order), as the hardware profile names it.
  size_t channel() const { return index_; }
  /// false for robot.joint(n) past the last joint, or a name nobody added.
  bool exists() const { return parts_ != nullptr; }

  /// Measured position at the motor shaft (rad), after SET_ZERO.
  float position() const;
  /// The same in degrees.
  float positionDegrees() const;
  /// Measured velocity at the motor shaft (rad/s).
  float velocity() const;
  /// The motor is powered (the computer sent ENABLE).
  bool enabled() const;
  /// The latched fault's protocol code ("LIMIT", "DRIVER"...), "" when none.
  const char* fault() const;

 private:
  friend class Robot;
  const char* name_ = "";
  size_t index_ = 0;
  detail::JointParts* parts_ = nullptr;
  Robot* robot_ = nullptr;
};

/// What addJoint() and addEncoder() return: true when the joint was added,
/// and the place to add more to it (Phase 7):
///
///     robot.addJoint("elbow", StepDir(16, 17, 4), As5047(5))
///         .jointEncoder(As5600())        // a second encoder, on the joint
///         .pidFollows(JOINT_ENCODER);    // the PID loop follows that one
///
/// A failed step stops the robot from starting, as a failed addJoint() does
/// (robot.error() says why).
class JointSetup {
 public:
  /// The joint (and every step chained on it) worked.
  operator bool() const { return ok_; }
  /// A second encoder, on the joint after the gearbox (Quadrature, As5047 or
  /// As5600): the app reads it as `pos2`, and the gear ratio, backlash and
  /// direction can be checked against the motor's encoder (ADR-0025). Its
  /// ratio and direction come from the hardware profile (CONFIGURE_JOINT
  /// `encoder2`). Any joint, an ODrive's too (read by the board). The same
  /// as the driver's own `.jointEncoder(...)`: `StepDir(...).jointEncoder(As5600())`.
  JointSetup jointEncoder(const EncoderSpec& encoder) const;
  /// Which encoder the PID loop follows: MOTOR_ENCODER (the default) or
  /// JOINT_ENCODER (needs .jointEncoder() first). A stepper or DC motor
  /// joint. The hardware profile's CONFIGURE_JOINT (`pid_source`) replaces it.
  JointSetup pidFollows(PidFollows source) const;

 private:
  friend class Robot;
  JointSetup(Robot* robot, size_t index, bool ok) : robot_(robot), index_(index), ok_(ok) {}
  Robot* robot_;
  size_t index_;
  bool ok_;
};

class Robot {
 public:
  /// The joints one robot can have (ROBOSIM_MAX_CHANNELS, at most 7: STATUS
  /// and TELEMETRY must fit one protocol line).
  static constexpr size_t kMaxJoints = sizes::kMaxJoints;
  /// The protocol's serial speed.
  static constexpr uint32_t kDefaultBaud = 921600;
  /// The protocol's TCP port (Wi-Fi).
  static constexpr uint16_t kDefaultPort = 5757;
  /// How often the "not started" reason is printed again (ms).
  static constexpr uint32_t kErrorRepeatMs = 2000;

  Robot();
  ~Robot();
  Robot(const Robot&) = delete;
  Robot& operator=(const Robot&) = delete;

  // --- setup() ------------------------------------------------------------------
  /// Add a joint: the next channel. `name` must stay valid (a "literal").
  /// false (and error() says why): the robot already started, the name is
  /// empty or taken, there is no slot left, or the driver couldn't be built.
  ///
  /// A stepper without an encoder: open loop, the position is the steps sent.
  JointSetup addJoint(const char* name, const StepDir& driver);
  /// A stepper with an encoder on its shaft (Quadrature, As5047 or As5600):
  /// closed loop.
  JointSetup addJoint(const char* name, const StepDir& driver, const EncoderSpec& encoder);
  /// A DC motor through an H-bridge, with its encoder.
  JointSetup addJoint(const char* name, const PwmHBridge& driver, const EncoderSpec& encoder);
  /// An ODrive axis on a CAN bus (its own loop, encoder and gains).
  JointSetup addJoint(const char* name, const ODrive& driver);
  /// An RC servo (its own loop; the position is the angle commanded).
  JointSetup addJoint(const char* name, const Servo& driver);
  /// A joint with only an encoder, no motor: it is measured, never driven
  /// (ENABLE is refused with NO_MOTOR). A passive axis, a measuring wheel.
  JointSetup addEncoder(const char* name, const EncoderSpec& encoder);

  /// An E-stop input on the built-in board: a normally closed switch to GND,
  /// so a broken wire also stops (active HIGH, internal pull-up). Before
  /// begin(). The E-stop must also cut motor power in hardware (SAFETY.md §1).
  void setEstopPin(int pin, bool active_high = true);

#if defined(ARDUINO)
  /// Talk to the computer over the USB serial port (Serial).
  bool begin(uint32_t baud = kDefaultBaud) { return begin(Serial, baud); }
#else
  /// The PC build has no Serial: the link set by setNativeLink() (tests).
  bool begin(uint32_t baud = kDefaultBaud);
  /// The PC build's stand-in for Serial, used by begin(baud).
  void setNativeLink(ITransport& link) { native_link_ = &link; }
#endif
  /// Talk to the computer over `serial` (any Arduino Stream: Serial, Serial2...).
  template <typename S>
  bool begin(S& serial, uint32_t baud) {
    detail::growBuffers(serial, 0);
    serial.begin(baud);
    stream_link_.bind(serial);
    return begin(static_cast<ITransport&>(stream_link_));
  }
  /// Advanced: talk over any ITransport (the protocol and "#" debug lines).
  bool begin(ITransport& link);
#if ROBOSIM_EASY_PLATFORM == ROBOSIM_EASY_PLATFORM_ESP32
  /// Talk to the computer over Wi-Fi: the board joins the network `ssid` and
  /// listens on TCP `port` (one computer at a time, ADR-0010). The USB serial
  /// port (115200 baud) then shows "# wifi: ..." lines: the address to
  /// connect to. Keep the password out of git (wifi_secrets.h, see the
  /// 03_WiFi example). Defined in easy/WiFiLink.h (included by RoboSim.h).
  bool beginWiFi(const char* ssid, const char* password, uint16_t port = kDefaultPort);
#endif
  /// Advanced: use `board` instead of the built-in one (tests: a settable
  /// clock). Before begin(). The control ticks then run inside update().
  void setBoard(IBoard& board);

  // --- loop() -------------------------------------------------------------------
  /// Call it in loop(), as often as possible. The first call starts the robot.
  void update();

  // --- your own code ------------------------------------------------------------
  size_t jointCount() const { return count_; }
  /// Joint `i` (addJoint() order). Past the last: a joint that doesn't exist().
  /// (An int, so robot.joint(0) isn't mistaken for a name.)
  Joint& joint(int i);
  /// The joint with this name, or one that doesn't exist().
  Joint& joint(const char* name);
  /// Running: the computer can connect.
  bool started() const { return started_; }
  /// false after a failed addJoint() or begin(): the robot won't start.
  bool ok() const { return error_[0] == '\0'; }
  /// Why the robot can't start ("" when ok()).
  const char* error() const { return error_; }
  /// Advanced: the RoboSimDevice underneath (its stats(), state()...).
  RoboSimDevice& device() { return device_; }

  /// One control tick of `dt` seconds (the control task calls it).
  void controlTick(float dt);

 private:
  friend class Joint;
  struct alignas(alignof(max_align_t)) JointSlot {
    unsigned char bytes[sizes::kJointBytes];
  };
  struct alignas(alignof(max_align_t)) BusSlot {
    unsigned char bytes[sizes::kCanBusBytes];
  };
  struct alignas(alignof(detail::BuiltinBoard)) BoardSlot {
    unsigned char bytes[sizeof(detail::BuiltinBoard)];
  };

  friend class JointSetup;
  bool admit(const char* name);
  JointSetup added(const char* name, detail::JointParts* parts, const char* error);
  /// A JointSetup step on joint `index` (`error` nullptr: it worked).
  JointSetup stepped(size_t index, bool ok, const char* error);
  detail::JointParts* partsAt(size_t index) { return joints_[index].parts_; }
  detail::CanBusParts* busFor(const CanBus& d, const char** error);
  bool start();
  void runDueTicks();
  bool jointsReady();
  void fail(const char* what, const char* name = nullptr);
  void say(const char* text);
  void say(const char* const* parts, size_t n);
  void sayError();
  /// The board lock around a read of joint `parts` (Joint).
  float sample(detail::JointParts* parts, Signal s);
  ChannelState stateOf(detail::JointParts* parts);

  RoboSimDevice device_;
  JointSlot joint_mem_[kMaxJoints];
  Joint joints_[kMaxJoints];
  size_t count_ = 0;
  Joint none_;

  BusSlot bus_mem_[sizes::kMaxCanBuses];
  detail::CanBusParts* buses_[sizes::kMaxCanBuses] = {};
  CanBus bus_desc_[sizes::kMaxCanBuses] = {};
  size_t bus_count_ = 0;

  BoardSlot board_mem_;
  detail::BuiltinBoard* builtin_ = nullptr;
  detail::BuiltinBoardConfig board_config_;
  IBoard* board_ = nullptr;

  detail::StreamLink stream_link_;
  detail::StreamLink debug_link_;  ///< Serial, when the protocol goes over Wi-Fi
  ITransport* link_ = nullptr;
  ITransport* debug_ = nullptr;
#if !defined(ARDUINO)
  ITransport* native_link_ = nullptr;
#endif

  /// Called by update() before poll() (the Wi-Fi link watches the network).
  void (*idle_hook_)(Robot&) = nullptr;

  bool started_ = false;
  bool control_task_ = false;
  uint64_t next_tick_us_ = 0;
  /// After start: host messages wait (unread) until every joint is ready()
  /// or this time has passed (an ODrive's first heartbeat; ENABLE needs one).
  bool warming_up_ = false;
  uint64_t warmup_until_us_ = 0;
  uint64_t error_said_us_ = 0;
  bool error_said_ = false;
  char error_[112] = "";
};

}  // namespace easy
}  // namespace robosim
