// The simple API on the PC (tests): every motor is simulated. A StepDir or a
// PwmHBridge joint is a SimMotor with a SimEncoder under a PidChannel (the
// simulated closed-loop stepper of native_device), and reports what the real
// board would report for it (motor and encoder types, telemetry, gains), so a
// sketch's CAPABILITIES are the same on the PC and on the board. There are no
// pins here: the descriptions are only checked.
//
// Phase 7: an As5047 or As5600 is a simulated magnetic encoder that reads the
// same shaft as a raw one-turn angle (AbsoluteEncoderBase does the turn
// counting, as on the board); a joint encoder reads the motor's shaft too
// (gear ratio 1); a Servo is a ServoMotorBase that records its pulse; an
// encoder-only joint has a NullMotor and reads a shaft nothing drives.
#include "Platform.h"

#if ROBOSIM_EASY_PLATFORM == ROBOSIM_EASY_PLATFORM_NATIVE

#include <new>

#include "../channel/AbsoluteEncoderBase.h"
#include "../channel/Channel.h"
#include "../channel/CommandedEncoder.h"
#include "../channel/NullMotor.h"
#include "../channel/PassThroughController.h"
#include "../channel/ServoMotorBase.h"
#include "../sim/SimEncoder.h"
#include "../sim/SimMotor.h"
#include "Backend.h"

namespace robosim {
namespace easy {
namespace detail {

namespace {

/// Where a simulated encoder reads its angle (rad).
using ReadAngle = float (*)(const void* source);

float motorAngle(const void* m) { return static_cast<const SimMotor*>(m)->position(); }

/// An ideal encoder on any angle (a quadrature joint encoder).
class SimShaftEncoder : public IEncoder {
 public:
  SimShaftEncoder(ReadAngle read, const void* source, uint32_t cpr)
      : read_(read), source_(source), cpr_(cpr) {}
  bool begin() override {
    last_ = read_(source_);
    return true;
  }
  void update(float dt) override {
    const float now = read_(source_);
    if (dt > 0.0f) {
      velocity_ += dt / (0.005f + dt) * ((now - last_) / dt - velocity_);
    }
    last_ = now;
  }
  int32_t readCounts() const override {
    return static_cast<int32_t>(lround(read_(source_) * static_cast<float>(cpr_) / kTwoPi));
  }
  float position() const override { return read_(source_); }
  float velocity() const override { return velocity_; }
  bool healthy() const override { return true; }

 private:
  ReadAngle read_;
  const void* source_;
  uint32_t cpr_;
  float last_ = 0.0f;
  float velocity_ = 0.0f;
};

/// A magnetic encoder (AS5047, AS5600) on any angle: the raw one-turn
/// reading the sensor would give.
class SimMagneticEncoder : public AbsoluteEncoderBase {
 public:
  SimMagneticEncoder(ReadAngle read, const void* source, uint16_t cpr, bool invert)
      : AbsoluteEncoderBase(cpr, invert), read_(read), source_(source), cpr_(cpr) {}

 protected:
  bool startHardware() override { return true; }
  bool readRaw(uint16_t* raw) override {
    // The physical angle: reversed() is AbsoluteEncoderBase's, as on the board.
    long counts =
        lround(read_(source_) * static_cast<float>(cpr_) / kTwoPi) % static_cast<long>(cpr_);
    if (counts < 0) {
      counts += cpr_;
    }
    *raw = static_cast<uint16_t>(counts);
    return true;
  }

 private:
  ReadAngle read_;
  const void* source_;
  uint16_t cpr_;
};

/// The encoder `e` reading `read(source)`. A Quadrature on a SimMotor is the
/// plain SimEncoder (as before Phase 7).
IEncoder& makeEncoder(EncoderBox& box, const EncoderSpec& e, ReadAngle read, const void* source,
                      const SimMotor* motor = nullptr) {
  switch (e.kind) {
    case EncoderSpec::Kind::As5047:
      return box.emplace<SimMagneticEncoder>(read, source, 16384, e.invert);
    case EncoderSpec::Kind::As5600:
      return box.emplace<SimMagneticEncoder>(read, source, 4096, e.invert);
    case EncoderSpec::Kind::Quadrature:
      break;
  }
  if (motor != nullptr) {
    return box.emplace<SimEncoder>(*motor);
  }
  return box.emplace<SimShaftEncoder>(read, source, e.quadrature.cpr);
}

/// A stepper or DC motor: a SimMotor under a PidChannel.
class SimParts : public JointParts {
 public:
  /// `encoder` nullptr: the open-loop stepper (its steps: the shaft).
  SimParts(const PartsKind& kind, const EncoderSpec* encoder)
      : kind_(&kind),
        channel_(motor_, encoder ? makeEncoder(encoder_, *encoder, &motorAngle, &motor_, &motor_)
                                 : encoder_.emplace<SimEncoder>(motor_)) {}

  IChannel& channel() override { return channel_; }
  ChannelInfo info() override { return pidInfo(*kind_); }
  void beforeTick(float dt) override { motor_.step(dt); }

 protected:
  const PartsKind* kind() const override { return kind_; }
  /// A simulated driver has no resolution to set: the settings are only checked.
  bool apply(const SettingsRequest& request) override {
    (void)request;
    return true;
  }
  Channel* encoderChannel() override { return &channel_; }
  IEncoder* buildJointEncoder(EncoderBox& box, const EncoderSpec& e) override {
    return &makeEncoder(box, e, &motorAngle, &motor_);
  }

 private:
  const PartsKind* kind_;
  SimMotor motor_;
  EncoderBox encoder_;
  PidChannel channel_;
};

/// An RC servo that only records its pulse (pulseUs()).
class SimServoMotor : public ServoMotorBase {
 public:
  explicit SimServoMotor(const ServoSettings& s) : ServoMotorBase(s) { setReady(true); }

 protected:
  void writePulse(uint16_t us) override { (void)us; }
  void stopPulses() override {}
};

float servoAngle(const void* m) { return static_cast<const SimServoMotor*>(m)->angle(); }

class SimServoParts : public JointParts {
 public:
  explicit SimServoParts(const Servo& d)
      : motor_(servoSettings(d)), encoder_(motor_), channel_(motor_, encoder_, controller_) {}

  IChannel& channel() override { return channel_; }
  ChannelInfo info() override { return pidInfo(kServo); }

 protected:
  const PartsKind* kind() const override { return &kServo; }
  bool apply(const SettingsRequest& r) override { return applyServo(motor_, r); }
  Channel* encoderChannel() override { return &channel_; }
  IEncoder* buildJointEncoder(EncoderBox& box, const EncoderSpec& e) override {
    return &makeEncoder(box, e, &servoAngle, &motor_);
  }

 private:
  SimServoMotor motor_;
  CommandedEncoder<SimServoMotor> encoder_;
  PassThroughController controller_;
  Channel channel_;
};

/// No motor: the encoder reads a shaft nothing drives.
class SimEncoderOnlyParts : public JointParts {
 public:
  explicit SimEncoderOnlyParts(const EncoderSpec& e)
      : kind_(&encoderOnlyKind(e.kind)),
        channel_(motor_, makeEncoder(encoder_, e, &motorAngle, &shaft_, &shaft_), controller_) {}

  IChannel& channel() override { return channel_; }
  ChannelInfo info() override { return pidInfo(*kind_); }

 protected:
  const PartsKind* kind() const override { return kind_; }
  bool apply(const SettingsRequest& request) override {
    (void)request;
    return true;
  }
  Channel* encoderChannel() override { return &channel_; }
  IEncoder* buildJointEncoder(EncoderBox& box, const EncoderSpec& e) override {
    return &makeEncoder(box, e, &motorAngle, &shaft_);
  }

 private:
  const PartsKind* kind_;
  NullMotor motor_;
  SimMotor shaft_;
  EncoderBox encoder_;
  PassThroughController controller_;
  Channel channel_;
};

static_assert(sizeof(SimParts) <= sizes::kJointBytes, "raise ROBOSIM_EASY_JOINT_BYTES");
static_assert(sizeof(SimServoParts) <= sizes::kJointBytes, "raise ROBOSIM_EASY_JOINT_BYTES");
static_assert(sizeof(SimEncoderOnlyParts) <= sizes::kJointBytes,
              "raise ROBOSIM_EASY_JOINT_BYTES");

}  // namespace

JointParts* buildStepDir(void* mem, const StepDir& driver, const EncoderSpec* encoder,
                         const char** error) {
  *error = checkStepDir(driver, encoder);
  if (*error != nullptr) {
    return nullptr;
  }
  return new (mem)
      SimParts(encoder ? closedLoopStepperKind(encoder->kind) : kStepperOpenLoop, encoder);
}

JointParts* buildPwmHBridge(void* mem, const PwmHBridge& driver, const EncoderSpec& encoder,
                            const char** error) {
  *error = checkPwmHBridge(driver, encoder);
  if (*error != nullptr) {
    return nullptr;
  }
  return new (mem) SimParts(dcKind(encoder.kind), &encoder);
}

JointParts* buildServo(void* mem, const Servo& driver, const char** error) {
  *error = checkServo(driver);
  if (*error != nullptr) {
    return nullptr;
  }
  return new (mem) SimServoParts(driver);
}

JointParts* buildEncoderOnly(void* mem, const EncoderSpec& encoder, const char** error) {
  *error = checkEncoder(encoder);
  if (*error != nullptr) {
    return nullptr;
  }
  return new (mem) SimEncoderOnlyParts(encoder);
}

bool beginBoard(BuiltinBoard& board) { return board.begin(); }

bool startControlTask(BuiltinBoard& board, void (*fn)(void* arg, float dt), void* arg) {
  (void)board;
  (void)fn;
  (void)arg;
  return false;  // robot.update() runs the ticks
}

IEncoder* buildEncoder(EncoderBox& box, const EncoderSpec& e, float (*angle)(const void*),
                       const void* source) {
  return &makeEncoder(box, e, angle, source);
}

}  // namespace detail
}  // namespace easy
}  // namespace robosim

#endif  // ROBOSIM_EASY_PLATFORM_NATIVE
