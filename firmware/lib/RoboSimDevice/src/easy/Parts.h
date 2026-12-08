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
#pragma once

#include <stdint.h>

#include "../channel/IChannel.h"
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
};

/// The motor and encoder types a kind of joint reports and accepts, and
/// which settings keys it takes.
struct PartsKind {
  const char* const* motor_type;    ///< one name
  const char* const* encoder_type;  ///< one name
  bool stepper;                     ///< takes steps_per_rev and microsteps
  bool cpr;                         ///< takes cpr
};

/// The three kinds the drivers of this API build (the ODrive's are its own).
extern const PartsKind kStepperClosedLoop;
extern const PartsKind kStepperOpenLoop;
extern const PartsKind kDcQuadrature;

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

 protected:
  /// The kind this joint is (for configure()). nullptr: takes no settings.
  virtual const PartsKind* kind() const { return nullptr; }
  /// Apply checked settings to the drivers. false refuses (NACK CONFIG).
  virtual bool apply(const SettingsRequest& request) {
    (void)request;
    return true;
  }
  /// The ChannelInfo of a PID channel of `k` (pos/vel control; telemetry pos,
  /// vel, err, out; 1 kHz; live gains kp, ki, kd, i_max), with this as settings.
  ChannelInfo pidInfo(const PartsKind& k);
};

/// The pins and numbers of a joint's description, checked the same way on
/// every platform: nullptr when fine, else what is wrong.
const char* checkStepDir(const StepDir& d, const Quadrature* encoder);
const char* checkPwmHBridge(const PwmHBridge& d, const Quadrature& encoder);

/// Parse CONFIGURE_JOINT's "motor" and "encoder" objects for `kind`.
/// false: another type, an unknown key, a wrong type or a value out of range.
bool parseSettings(const PartsKind& kind, const char* motor, const char* encoder,
                   SettingsRequest* out);

}  // namespace detail
}  // namespace easy
}  // namespace robosim
