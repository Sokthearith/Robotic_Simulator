// JointParts: the driver objects of one joint, built by robot.addJoint() in a
// fixed slot of the Robot (no heap). Each platform (PlatformEsp32.cpp,
// PlatformNative.cpp, ODriveBinding.cpp) defines its kinds of parts; the Robot
// only sees this interface.
//
// A JointParts is also the channel's IDriverSettings: it applies
// CONFIGURE_JOINT's "motor" and "encoder" objects as the esp32 port's
// ClosedLoopStepperSettings does (same keys, same ranges, same rule: anything
// unknown refuses the whole message, so nothing changes):
//
//   stepper with an encoder  "motor": {"type": "stepper_closed_loop", "steps_per_rev",
//                                      "microsteps"}
//                            "encoder": {"type": "quadrature", "cpr"}
//   stepper without one      "motor": {"type": "stepper_open_loop", "steps_per_rev", "microsteps"}
//                            "encoder": {"type": "step_count"}
//   DC motor                 "motor": {"type": "dc"}
//                            "encoder": {"type": "quadrature", "cpr"}
//   RC servo (Phase 7)       "motor": {"type": "rc_servo", "min_us", "max_us", "range", "park"}
//                            "encoder": {"type": "commanded"}
//   encoder only (Phase 7)   "motor": {"type": "none"}
//                            "encoder": {"type": "quadrature", "cpr"} (or as5047_spi, as5600)
//
// A stepper or DC motor's encoder may also be "as5047_spi" (takes "cpr" for
// the profile's sake: the SPI angle is 14 bits whatever it says) or "as5600"
// (no settings).
#pragma once

#include <stddef.h>
#include <stdint.h>

#include <new>

#include "../channel/Channel.h"
#include "../channel/IChannel.h"
#include "../channel/ServoMotorBase.h"
#include "../device/ChannelInfo.h"
#include "Drivers.h"

namespace robosim {
namespace easy {
namespace detail {

/// What CONFIGURE_JOINT asked for, checked. A `has_` flag is false when the
/// key was absent (keep the current value).
struct SettingsRequest {
  bool has_steps_per_rev = false;
  uint32_t steps_per_rev = 0;
  bool has_microsteps = false;
  uint32_t microsteps = 0;
  bool has_cpr = false;
  uint32_t cpr = 0;
  // An RC servo's (each checked alone here; together by ServoMotorBase::valid()).
  bool has_min_us = false;
  uint32_t min_us = 0;
  bool has_max_us = false;
  uint32_t max_us = 0;
  bool has_range = false;
  float range = 0.0f;
  bool has_park = false;
  float park = 0.0f;
};

/// What a joint's channel is built around.
enum class PartsFamily : uint8_t {
  Pid,          ///< a stepper or DC motor under the Channel's PID (live gains)
  Servo,        ///< an RC servo: its own loop, the setpoint passed through
  EncoderOnly,  ///< no motor ("none"): it only measures
};

/// The motor and encoder types a kind of joint reports and accepts, and
/// which settings keys it takes.
struct PartsKind {
  const char* const* motor_type;    ///< one name
  const char* const* encoder_type;  ///< one name
  bool stepper;                     ///< takes steps_per_rev and microsteps
  bool cpr;                         ///< takes cpr
  PartsFamily family;
};

/// The kinds the drivers of this API build (the ODrive's are its own).
extern const PartsKind kStepperClosedLoop;  ///< with a quadrature encoder
extern const PartsKind kStepperOpenLoop;
extern const PartsKind kDcQuadrature;
extern const PartsKind kServo;
/// The kind for this encoder: a closed-loop stepper's, a DC motor's, or an
/// encoder-only joint's.
const PartsKind& closedLoopStepperKind(EncoderSpec::Kind encoder);
const PartsKind& dcKind(EncoderSpec::Kind encoder);
const PartsKind& encoderOnlyKind(EncoderSpec::Kind encoder);
/// The encoder type name ("quadrature", "as5047_spi", "as5600"), as a list of one.
const char* const* encoderTypeName(EncoderSpec::Kind encoder);

/// Bytes for one encoder driver (EncoderBox).
constexpr size_t kEncoderBytes = 192;

/// One encoder driver of any kind, built in place (no heap), destroyed with
/// the box. A joint's parts hold their encoders in these, so one class
/// serves every encoder kind.
class EncoderBox {
 public:
  EncoderBox() = default;
  EncoderBox(const EncoderBox&) = delete;
  EncoderBox& operator=(const EncoderBox&) = delete;
  ~EncoderBox() {
    if (encoder_ != nullptr) {
      encoder_->~IEncoder();
    }
  }
  /// Build a `T` from `args` (once).
  template <typename T, typename... Args>
  T& emplace(Args&&... args) {
    static_assert(sizeof(T) <= kEncoderBytes, "raise kEncoderBytes");
    static_assert(alignof(T) <= alignof(max_align_t), "over-aligned encoder");
    T* t = new (mem_) T(static_cast<Args&&>(args)...);
    encoder_ = t;
    return *t;
  }
  IEncoder* get() const { return encoder_; }

 private:
  alignas(max_align_t) unsigned char mem_[kEncoderBytes];
  IEncoder* encoder_ = nullptr;
};

/// The settings of a Servo() description, in the units of the protocol.
ServoSettings servoSettings(const Servo& d);
/// CONFIGURE_JOINT's servo keys onto `motor` (absent keys keep their value).
/// false: the result isn't valid (park outside the travel, min >= max...).
bool applyServo(ServoMotorBase& motor, const SettingsRequest& r);

/// The limits ClosedLoopStepperSettings uses.
constexpr uint32_t kMaxStepsPerRev = 100000;
constexpr uint32_t kMaxMicrosteps = 256;  // a power of two
constexpr uint32_t kMaxCpr = 1u << 24;

class JointParts : public IDriverSettings {
 public:
  ~JointParts() override = default;

  virtual IChannel& channel() = 0;
  /// What CAPABILITIES says about the channel.
  virtual ChannelInfo info() = 0;
  /// Before each control tick, outside the board lock (the PC build steps
  /// its simulated motors here). Nothing on a board.
  virtual void beforeTick(float dt) { (void)dt; }
  /// Whether the joint's drive has been heard from (an ODrive's heartbeat),
  /// so the host's ENABLE can work. Read under the board lock. The robot holds
  /// back host messages for up to kWarmupUs after starting until every joint
  /// is ready.
  virtual bool ready() { return true; }

  /// CONFIGURE_JOINT's driver settings (IDriverSettings), for the kinds that
  /// use kind() / apply(). Refused while the channel is enabled.
  bool configure(const char* motor, const char* encoder) override;

  /// The sketch's .jointEncoder(e): a second encoder, on the joint (Phase 7,
  /// ADR-0025). false and `*error`: this kind of joint can't have one, it
  /// has one already, or the description is wrong.
  bool addJointEncoder(const EncoderSpec& e, const char** error);
  /// The sketch's .pidFollows(f). false and `*error`: not a PID joint, or
  /// JOINT_ENCODER without a joint encoder.
  bool pidFollows(PidFollows f, const char** error);

 protected:
  /// The joint's Channel, for a joint encoder (nullptr: this kind can't
  /// have one through a Channel).
  virtual Channel* encoderChannel() { return nullptr; }
  /// Whether this joint takes a joint encoder, and give it one (built by
  /// buildJointEncoder()). By default: the encoderChannel()'s. An ODrive
  /// joint overrides both (ODriveChannel::setJointEncoder).
  virtual bool takesJointEncoder() { return encoderChannel() != nullptr; }
  virtual void attachJointEncoder(IEncoder* encoder);
  /// `info` plus the joint encoder's type in `encoder2`, when it has one.
  void addJointEncoderInfo(ChannelInfo& info) const;
  /// Build the joint encoder in `box` (the platform's drivers).
  virtual IEncoder* buildJointEncoder(EncoderBox& box, const EncoderSpec& e) {
    (void)box;
    (void)e;
    return nullptr;
  }
  /// The kind this joint is (for configure()). nullptr: takes no settings.
  virtual const PartsKind* kind() const { return nullptr; }
  /// Apply checked settings to the drivers. false refuses (NACK CONFIG).
  virtual bool apply(const SettingsRequest& request) {
    (void)request;
    return true;
  }
  /// The ChannelInfo of a channel of `k` (pos/vel control; telemetry pos,
  /// vel, err, out; 1 kHz; a PID kind: live gains kp, ki, kd, i_max; an
  /// encoder-only kind: no control, telemetry pos and vel), with this as
  /// settings; plus encoder2 and pos2 with a joint encoder.
  ChannelInfo pidInfo(const PartsKind& k);

 private:
  EncoderBox joint_encoder_;
  const char* const* joint_encoder_type_ = nullptr;
};

/// The pins and numbers of a joint's description, checked the same way on
/// every platform: nullptr when fine, else what is wrong.
const char* checkStepDir(const StepDir& d, const EncoderSpec* encoder);
const char* checkPwmHBridge(const PwmHBridge& d, const EncoderSpec& encoder);
const char* checkServo(const Servo& d);
const char* checkEncoder(const EncoderSpec& e);

/// Parse CONFIGURE_JOINT's "motor" and "encoder" objects for `kind`.
/// false: another type, an unknown key, a wrong type or a value out of range.
bool parseSettings(const PartsKind& kind, const char* motor, const char* encoder,
                   SettingsRequest* out);

}  // namespace detail
}  // namespace easy
}  // namespace robosim
