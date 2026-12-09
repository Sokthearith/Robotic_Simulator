// The simple API on an ESP32 (Arduino core): the descriptions become the
// esp32 and Arduino ports' drivers (HARDWARE_ABSTRACTION.md §6):
//
//   StepDir            esp32::StepDirMotor (hardware timer)
//   Quadrature         esp32::QuadratureEncoder (PCNT pulse counter)
//   As5047             esp32::As5047Encoder (SPI)
//   As5600             esp32::As5600Encoder (I2C)
//   StepDir, no encoder  StepCountEncoder (open loop: the steps sent)
//   PwmHBridge         arduino::PwmHBridgeMotor (analogWrite = LEDC; inIn: dual PWM)
//
// each under a PidChannel; and (Phase 7)
//
//   Servo              esp32::HobbyServoMotor (LEDC, 50 Hz) + CommandedEncoder,
//                      under a Channel with a PassThroughController
//   addEncoder()       NullMotor + the encoder, under a Channel (never enabled)
//
// The board is an Esp32Board with its 1 kHz control task (core 1, above loop()).
#include "Platform.h"

#if ROBOSIM_EASY_PLATFORM == ROBOSIM_EASY_PLATFORM_ESP32

#include <new>

#include "../boards/arduino/PwmHBridgeMotor.h"
#include "../boards/esp32/QuadratureEncoder.h"
#include "../boards/esp32/StepDirMotor.h"
#include "../boards/esp32/As5047Encoder.h"
#include "../boards/esp32/As5600Encoder.h"
#include "../boards/esp32/HobbyServoMotor.h"
#include "../channel/Channel.h"
#include "../channel/CommandedEncoder.h"
#include "../channel/NullMotor.h"
#include "../channel/PassThroughController.h"
#include "Backend.h"
#include "StepCountEncoder.h"

namespace robosim {
namespace easy {
namespace detail {

namespace {

constexpr float kEncoderMaxRevPerS = 50.0f;  // faster = an implausible jump
constexpr uint32_t kEncoderGlitchNs = 1000;

esp32::StepDirConfig stepDirConfig(const StepDir& d) {
  esp32::StepDirConfig c;
  c.step_pin = d.step_pin;
  c.dir_pin = d.dir_pin;
  c.en_pin = d.enable_pin;
  c.en_active_high = d.enable_active_high;
  c.dir_invert = d.invert;
  c.max_step_rate = d.max_step_rate_;
  c.dir_setup_us = d.dir_setup_us_;
  c.steps_per_rev = d.steps_per_rev_;
  c.microsteps = d.microsteps_;
  return c;
}

esp32::QuadratureConfig quadratureConfig(const Quadrature& e) {
  esp32::QuadratureConfig c;
  c.pin_a = e.a_pin;
  c.pin_b = e.b_pin;
  c.cpr = e.cpr;
  c.invert = e.invert;
  c.pullups = e.pullups_;
  c.glitch_ns = kEncoderGlitchNs;
  c.max_rev_per_s = kEncoderMaxRevPerS;
  return c;
}

/// Build the encoder `e` in `box` (its begin() comes with the channel's).
IEncoder& makeEncoder(EncoderBox& box, const EncoderSpec& e) {
  switch (e.kind) {
    case EncoderSpec::Kind::As5047: {
      esp32::As5047Config c;
      c.cs_pin = e.cs_pin;
      c.invert = e.invert;
      return box.emplace<esp32::As5047Encoder>(c);
    }
    case EncoderSpec::Kind::As5600: {
      esp32::As5600Config c;
      c.invert = e.invert;
      return box.emplace<esp32::As5600Encoder>(c);
    }
    case EncoderSpec::Kind::Quadrature:
      break;
  }
  return box.emplace<esp32::QuadratureEncoder>(quadratureConfig(e.quadrature));
}

/// CONFIGURE_JOINT's cpr: a quadrature encoder takes it; an AS5047's SPI
/// angle is 14 bits whatever it says (accepted, nothing to set).
bool applyCpr(EncoderBox& box, EncoderSpec::Kind kind, const SettingsRequest& r) {
  if (!r.has_cpr || kind != EncoderSpec::Kind::Quadrature) {
    return true;
  }
  return static_cast<esp32::QuadratureEncoder*>(box.get())->setCpr(r.cpr);
}

arduino::PwmHBridgeConfig hBridgeConfig(const PwmHBridge& d) {
  arduino::PwmHBridgeConfig c;
  if (d.in_in) {
    c.pwm_pin = -1;  // dual PWM: IN1 and IN2 carry the duty
    c.in1_pin = d.pwm_pin;
    c.in2_pin = d.dir_pin;
  } else {
    c.pwm_pin = d.pwm_pin;
    c.in1_pin = d.dir_pin;
    c.in2_pin = d.in2_pin;
  }
  c.pwm_hz = d.frequency_hz_;
  c.en_pin = d.enable_pin;
  c.en_active_high = d.enable_active_high;
  c.invert = d.invert;
  c.deadband = d.deadband_;
  return c;
}

/// A stepper with an encoder on its shaft.
class ClosedLoopStepperParts : public JointParts {
 public:
  ClosedLoopStepperParts(const StepDir& d, const EncoderSpec& e)
      : encoder_kind_(e.kind), motor_(stepDirConfig(d)), channel_(motor_, makeEncoder(encoder_, e)) {}
  bool beginMotor() { return motor_.begin(); }

  IChannel& channel() override { return channel_; }
  ChannelInfo info() override { return pidInfo(closedLoopStepperKind(encoder_kind_)); }

 protected:
  const PartsKind* kind() const override { return &closedLoopStepperKind(encoder_kind_); }
  bool apply(const SettingsRequest& r) override {
    const uint32_t steps = r.has_steps_per_rev ? r.steps_per_rev : motor_.stepsPerRev();
    const uint32_t micro = r.has_microsteps ? r.microsteps : motor_.microsteps();
    return motor_.setResolution(steps, micro) && applyCpr(encoder_, encoder_kind_, r);
  }
  Channel* encoderChannel() override { return &channel_; }
  IEncoder* buildJointEncoder(EncoderBox& box, const EncoderSpec& e) override {
    return &makeEncoder(box, e);
  }

 private:
  EncoderSpec::Kind encoder_kind_;
  esp32::StepDirMotor motor_;
  EncoderBox encoder_;
  PidChannel channel_;
};

/// A stepper without an encoder: the position is the steps sent.
class OpenLoopStepperParts : public JointParts {
 public:
  explicit OpenLoopStepperParts(const StepDir& d)
      : motor_(stepDirConfig(d)), encoder_(motor_), channel_(motor_, encoder_) {}
  bool beginMotor() { return motor_.begin(); }

  IChannel& channel() override { return channel_; }
  ChannelInfo info() override { return pidInfo(kStepperOpenLoop); }

 protected:
  const PartsKind* kind() const override { return &kStepperOpenLoop; }
  bool apply(const SettingsRequest& r) override {
    const uint32_t steps = r.has_steps_per_rev ? r.steps_per_rev : motor_.stepsPerRev();
    const uint32_t micro = r.has_microsteps ? r.microsteps : motor_.microsteps();
    return motor_.setResolution(steps, micro);
  }
  Channel* encoderChannel() override { return &channel_; }
  IEncoder* buildJointEncoder(EncoderBox& box, const EncoderSpec& e) override {
    return &makeEncoder(box, e);
  }

 private:
  esp32::StepDirMotor motor_;
  StepCountEncoder<esp32::StepDirMotor> encoder_;
  PidChannel channel_;
};

/// A DC motor through an H-bridge, with its encoder.
class DcParts : public JointParts {
 public:
  DcParts(const PwmHBridge& d, const EncoderSpec& e)
      : encoder_kind_(e.kind), motor_(hBridgeConfig(d)), channel_(motor_, makeEncoder(encoder_, e)) {}
  bool beginMotor() { return motor_.begin(); }

  IChannel& channel() override { return channel_; }
  ChannelInfo info() override { return pidInfo(dcKind(encoder_kind_)); }

 protected:
  const PartsKind* kind() const override { return &dcKind(encoder_kind_); }
  bool apply(const SettingsRequest& r) override { return applyCpr(encoder_, encoder_kind_, r); }
  Channel* encoderChannel() override { return &channel_; }
  IEncoder* buildJointEncoder(EncoderBox& box, const EncoderSpec& e) override {
    return &makeEncoder(box, e);
  }

 private:
  EncoderSpec::Kind encoder_kind_;
  arduino::PwmHBridgeMotor motor_;
  EncoderBox encoder_;
  PidChannel channel_;
};

/// An RC servo: its own loop; the position is the angle commanded.
class ServoParts : public JointParts {
 public:
  explicit ServoParts(const Servo& d)
      : motor_(d.pin, servoSettings(d)), encoder_(motor_), channel_(motor_, encoder_, controller_) {}
  bool beginMotor() { return motor_.begin(); }

  IChannel& channel() override { return channel_; }
  ChannelInfo info() override { return pidInfo(kServo); }

 protected:
  const PartsKind* kind() const override { return &kServo; }
  bool apply(const SettingsRequest& r) override { return applyServo(motor_, r); }
  Channel* encoderChannel() override { return &channel_; }
  IEncoder* buildJointEncoder(EncoderBox& box, const EncoderSpec& e) override {
    return &makeEncoder(box, e);
  }

 private:
  esp32::HobbyServoMotor motor_;
  CommandedEncoder<esp32::HobbyServoMotor> encoder_;
  PassThroughController controller_;
  Channel channel_;
};

/// An encoder with no motor: measured, never driven (NO_MOTOR).
class EncoderOnlyParts : public JointParts {
 public:
  explicit EncoderOnlyParts(const EncoderSpec& e)
      : encoder_kind_(e.kind), channel_(motor_, makeEncoder(encoder_, e), controller_) {}
  bool beginMotor() { return true; }

  IChannel& channel() override { return channel_; }
  ChannelInfo info() override { return pidInfo(encoderOnlyKind(encoder_kind_)); }

 protected:
  const PartsKind* kind() const override { return &encoderOnlyKind(encoder_kind_); }
  bool apply(const SettingsRequest& r) override { return applyCpr(encoder_, encoder_kind_, r); }
  Channel* encoderChannel() override { return &channel_; }
  IEncoder* buildJointEncoder(EncoderBox& box, const EncoderSpec& e) override {
    return &makeEncoder(box, e);
  }

 private:
  EncoderSpec::Kind encoder_kind_;
  NullMotor motor_;
  EncoderBox encoder_;
  PassThroughController controller_;
  Channel channel_;
};

static_assert(sizeof(ClosedLoopStepperParts) <= sizes::kJointBytes,
              "raise ROBOSIM_EASY_JOINT_BYTES");
static_assert(sizeof(OpenLoopStepperParts) <= sizes::kJointBytes, "raise ROBOSIM_EASY_JOINT_BYTES");
static_assert(sizeof(DcParts) <= sizes::kJointBytes, "raise ROBOSIM_EASY_JOINT_BYTES");
static_assert(sizeof(ServoParts) <= sizes::kJointBytes, "raise ROBOSIM_EASY_JOINT_BYTES");
static_assert(sizeof(EncoderOnlyParts) <= sizes::kJointBytes, "raise ROBOSIM_EASY_JOINT_BYTES");

/// Build `T` in `mem` and begin its motor (pins safe at once, SAFETY.md rule 1).
template <typename T, typename... Args>
JointParts* build(void* mem, const char** error, const char* motor_error, Args&&... args) {
  T* parts = new (mem) T(args...);
  if (!parts->beginMotor()) {
    *error = motor_error;
    parts->~T();
    return nullptr;
  }
  return parts;
}

}  // namespace

JointParts* buildStepDir(void* mem, const StepDir& driver, const EncoderSpec* encoder,
                         const char** error) {
  *error = checkStepDir(driver, encoder);
  if (*error != nullptr) {
    return nullptr;
  }
  const char* motor_error = "StepDir: a pin can't be used, or no step timer is left";
  if (encoder != nullptr) {
    return build<ClosedLoopStepperParts>(mem, error, motor_error, driver, *encoder);
  }
  return build<OpenLoopStepperParts>(mem, error, motor_error, driver);
}

JointParts* buildPwmHBridge(void* mem, const PwmHBridge& driver, const EncoderSpec& encoder,
                            const char** error) {
  *error = checkPwmHBridge(driver, encoder);
  if (*error != nullptr) {
    return nullptr;
  }
  return build<DcParts>(mem, error, "PwmHBridge: a pin can't be used (a PWM pin?)", driver,
                        encoder);
}

JointParts* buildServo(void* mem, const Servo& driver, const char** error) {
  *error = checkServo(driver);
  if (*error != nullptr) {
    return nullptr;
  }
  return build<ServoParts>(mem, error, "Servo: the pin can't be used, or no PWM channel is left",
                           driver);
}

JointParts* buildEncoderOnly(void* mem, const EncoderSpec& encoder, const char** error) {
  *error = checkEncoder(encoder);
  if (*error != nullptr) {
    return nullptr;
  }
  return build<EncoderOnlyParts>(mem, error, "", encoder);
}

bool beginBoard(BuiltinBoard& board) { return board.begin(); }

bool startControlTask(BuiltinBoard& board, void (*fn)(void* arg, float dt), void* arg) {
  return board.startControlTask(fn, arg);
}

IEncoder* buildEncoder(EncoderBox& box, const EncoderSpec& e, float (*angle)(const void*),
                       const void* source) {
  (void)angle;  // a board reads the real encoder
  (void)source;
  return &makeEncoder(box, e);
}

}  // namespace detail
}  // namespace easy
}  // namespace robosim

#endif  // ROBOSIM_EASY_PLATFORM_ESP32
