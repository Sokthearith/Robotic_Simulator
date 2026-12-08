// The simple API on the PC (tests): every motor is simulated. A StepDir or a
// PwmHBridge joint is a SimMotor with a SimEncoder under a PidChannel (the
// simulated closed-loop stepper of native_device), and reports what the real
// board would report for it (motor and encoder types, telemetry, gains), so a
// sketch's CAPABILITIES are the same on the PC and on the board. There are no
// pins here: the descriptions are only checked.
#include "Platform.h"

#if ROBOSIM_EASY_PLATFORM == ROBOSIM_EASY_PLATFORM_NATIVE

#include <new>

#include "../channel/Channel.h"
#include "../sim/SimEncoder.h"
#include "../sim/SimMotor.h"
#include "Backend.h"

namespace robosim {
namespace easy {
namespace detail {

namespace {

class SimParts : public JointParts {
 public:
  explicit SimParts(const PartsKind& kind)
      : kind_(&kind), encoder_(motor_), channel_(motor_, encoder_) {}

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

 private:
  const PartsKind* kind_;
  SimMotor motor_;
  SimEncoder encoder_;
  PidChannel channel_;
};

static_assert(sizeof(SimParts) <= sizes::kJointBytes, "raise ROBOSIM_EASY_JOINT_BYTES");

}  // namespace

JointParts* buildStepDir(void* mem, const StepDir& driver, const Quadrature* encoder,
                         const char** error) {
  *error = checkStepDir(driver, encoder);
  if (*error != nullptr) {
    return nullptr;
  }
  return new (mem) SimParts(encoder ? kStepperClosedLoop : kStepperOpenLoop);
}

JointParts* buildPwmHBridge(void* mem, const PwmHBridge& driver, const Quadrature& encoder,
                            const char** error) {
  *error = checkPwmHBridge(driver, encoder);
  if (*error != nullptr) {
    return nullptr;
  }
  return new (mem) SimParts(kDcQuadrature);
}

bool beginBoard(BuiltinBoard& board) { return board.begin(); }

bool startControlTask(BuiltinBoard& board, void (*fn)(void* arg, float dt), void* arg) {
  (void)board;
  (void)fn;
  (void)arg;
  return false;  // robot.update() runs the ticks
}

}  // namespace detail
}  // namespace easy
}  // namespace robosim

#endif  // ROBOSIM_EASY_PLATFORM_NATIVE
