// The simple API on an ESP32 (Arduino core): the descriptions become the
// esp32 and Arduino ports' drivers (HARDWARE_ABSTRACTION.md §6):
//
//   StepDir            esp32::StepDirMotor (hardware timer)
//   Quadrature         esp32::QuadratureEncoder (PCNT pulse counter)
//   StepDir, no encoder  StepCountEncoder (open loop: the steps sent)
//   PwmHBridge         arduino::PwmHBridgeMotor (analogWrite)
//
// each under a PidChannel, and the board is an Esp32Board with its 1 kHz
// control task (core 1, above loop()).
#include "Platform.h"

#if ROBOSIM_EASY_PLATFORM == ROBOSIM_EASY_PLATFORM_ESP32

#include <new>

#include "../boards/arduino/PwmHBridgeMotor.h"
#include "../boards/esp32/QuadratureEncoder.h"
#include "../boards/esp32/StepDirMotor.h"
#include "../channel/Channel.h"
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

arduino::PwmHBridgeConfig hBridgeConfig(const PwmHBridge& d) {
  arduino::PwmHBridgeConfig c;
  c.pwm_pin = d.pwm_pin;
  c.in1_pin = d.dir_pin;
  c.in2_pin = d.in2_pin;
  c.en_pin = d.enable_pin;
  c.en_active_high = d.enable_active_high;
  c.invert = d.invert;
  c.deadband = d.deadband_;
  return c;
}

/// A stepper with an encoder on its shaft.
class ClosedLoopStepperParts : public JointParts {
 public:
  ClosedLoopStepperParts(const StepDir& d, const Quadrature& e)
      : motor_(stepDirConfig(d)), encoder_(quadratureConfig(e)), channel_(motor_, encoder_) {}
  bool beginMotor() { return motor_.begin(); }

  IChannel& channel() override { return channel_; }
  ChannelInfo info() override { return pidInfo(kStepperClosedLoop); }

 protected:
  const PartsKind* kind() const override { return &kStepperClosedLoop; }
  bool apply(const SettingsRequest& r) override {
    const uint32_t steps = r.has_steps_per_rev ? r.steps_per_rev : motor_.stepsPerRev();
    const uint32_t micro = r.has_microsteps ? r.microsteps : motor_.microsteps();
    return motor_.setResolution(steps, micro) && (!r.has_cpr || encoder_.setCpr(r.cpr));
  }

 private:
  esp32::StepDirMotor motor_;
  esp32::QuadratureEncoder encoder_;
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

 private:
  esp32::StepDirMotor motor_;
  StepCountEncoder<esp32::StepDirMotor> encoder_;
  PidChannel channel_;
};

/// A DC motor through an H-bridge, with its encoder on the PCNT counter.
class DcParts : public JointParts {
 public:
  DcParts(const PwmHBridge& d, const Quadrature& e)
      : motor_(hBridgeConfig(d)), encoder_(quadratureConfig(e)), channel_(motor_, encoder_) {}
  bool beginMotor() { return motor_.begin(); }

  IChannel& channel() override { return channel_; }
  ChannelInfo info() override { return pidInfo(kDcQuadrature); }

 protected:
  const PartsKind* kind() const override { return &kDcQuadrature; }
  bool apply(const SettingsRequest& r) override { return !r.has_cpr || encoder_.setCpr(r.cpr); }

 private:
  arduino::PwmHBridgeMotor motor_;
  esp32::QuadratureEncoder encoder_;
  PidChannel channel_;
};

static_assert(sizeof(ClosedLoopStepperParts) <= sizes::kJointBytes,
              "raise ROBOSIM_EASY_JOINT_BYTES");
static_assert(sizeof(OpenLoopStepperParts) <= sizes::kJointBytes, "raise ROBOSIM_EASY_JOINT_BYTES");
static_assert(sizeof(DcParts) <= sizes::kJointBytes, "raise ROBOSIM_EASY_JOINT_BYTES");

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

JointParts* buildStepDir(void* mem, const StepDir& driver, const Quadrature* encoder,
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

JointParts* buildPwmHBridge(void* mem, const PwmHBridge& driver, const Quadrature& encoder,
                            const char** error) {
  *error = checkPwmHBridge(driver, encoder);
  if (*error != nullptr) {
    return nullptr;
  }
  return build<DcParts>(mem, error, "PwmHBridge: a pin can't be used", driver, encoder);
}

bool beginBoard(BuiltinBoard& board) { return board.begin(); }

bool startControlTask(BuiltinBoard& board, void (*fn)(void* arg, float dt), void* arg) {
  return board.startControlTask(fn, arg);
}

}  // namespace detail
}  // namespace easy
}  // namespace robosim

#endif  // ROBOSIM_EASY_PLATFORM_ESP32
