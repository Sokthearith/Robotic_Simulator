// Channel: one actuator + its feedback, under closed-loop control with limits
// and latched faults (HARDWARE_ABSTRACTION.md §6, DEVICE_PROTOCOL.md §3 and §6,
// SAFETY.md rules 2, 4 and 6).
//
// The control loop calls update(dt) at a fixed rate (1 kHz). The protocol side
// calls the rest. The Channel itself has no locking: a board that runs the
// control loop in another task or an ISR must serialise the calls.
//
// Behaviour matches FakeDevice's SimChannel (hardware/devices/fake.py), which
// is the protocol reference:
// - motion (setPosition, setVelocity) needs enabled, no latched fault, and an
//   ENABLE after the last CLEAR_FAULT;
// - a target outside [min, max] or a speed over `vel` is refused (LIMIT);
// - checked on every tick while enabled, on the measured state:
//   - outside [min, max] and driving further out, or |vel| > 1.2 × limit
//     → decel stop, latch LIMIT;
//   - |setpoint − measured| > the following-error threshold
//     → disable, latch FOLLOWING_ERROR;
// - an unhealthy encoder (checked enabled or not) → disable, latch ENCODER.
//
// Phase 7 (each behind its config.h switch):
// - a second encoder on the joint (ROBOSIM_DUAL_ENCODER, ADR-0025):
//   setJointEncoder(), CONFIGURE_JOINT's encoder2 {ratio, invert} and
//   pid_source. `pos` is the encoder the PID follows (and the following-error
//   check), `pos2` the other one; without a joint encoder in use pos2 = pos.
//   SET_ZERO sets both to the new position;
// - a motor that isn't there (NullMotor: ENABLE and motion → NoMotor) or that
//   takes a position (an RC servo, MotorCapabilities::position_output, with a
//   PassThroughController): never commanded 0 to stop, and ENABLE powers it
//   before reading where it is (it jumps to its park angle);
// - TEST_MOVE (ROBOSIM_TEST_MOVE, ADR-0029): open loop at duty × the motor's
//   output (a velocity motor: × limits.vel), until an encoder moved |travel|,
//   the timeout, or any stop, then disabled. Bounded here, whatever the host:
//   |travel| <= test_move_max, duty <= 0.3, at most 2 s.
//
// It implements IChannel, the interface RoboSimDevice drives channels
// through; the methods below keep their own names, so code that holds a
// Channel works as before.
#pragma once

#include <stdint.h>

#include "../compat.h"
#include "../config.h"

#include "IChannel.h"
#include "IController.h"
#include "IEncoder.h"
#include "IMotor.h"
#include "PidController.h"
#include "Trajectory.h"
#include "Types.h"

namespace robosim {

class Channel : public IChannel {
 public:
  /// Default following-error threshold (rad), FakeDevice's.
  static constexpr float kDefaultFollowingErrorLimit = 0.5f;
  /// Measured |vel| above this × limits.vel is a LIMIT fault. Margin for
  /// encoder velocity noise; the trajectory itself never exceeds the limit.
  static constexpr float kOverspeedFactor = 1.2f;

  Channel(IMotor& motor, IEncoder& encoder, IController& controller);
  Channel(const Channel&) = delete;
  Channel& operator=(const Channel&) = delete;

  /// Start the encoder and leave the motor disabled (SAFETY.md rule 1).
  /// false: the encoder didn't start (update() will latch ENCODER).
  bool begin() override;

  // --- configuration (CONFIGURE_JOINT) ------------------------------------
  /// Refused with Config while enabled, or if a value is invalid.
  /// The overload without gains keeps the current ones (`pid` omitted).
  Result configure(const Limits& limits, const PidGains& pid, StopMode stop_mode);
  Result configure(const Limits& limits, StopMode stop_mode);
  /// IChannel's form: `pid` nullptr keeps the current gains.
  Result configure(const Limits& limits, const PidGains* pid, StopMode stop_mode) override;
#if ROBOSIM_DUAL_ENCODER
  /// Phase 7 (ADR-0025): a second encoder, on the joint (nullptr: none).
  /// Before begin(). Its position() is in joint units; the channel reports it
  /// as `pos2` in channel units (× CONFIGURE_JOINT's encoder2 `ratio`, sign
  /// flipped by its `invert`). The ChannelInfo should list its type in `encoder2`.
  void setJointEncoder(IEncoder* encoder);
  IEncoder* jointEncoder() const { return encoder2_; }
  /// Which encoder the PID follows until CONFIGURE_JOINT says (`pid_source`).
  /// Joint needs a joint encoder. Refused (false) while enabled.
  bool setPidSource(PidSource source);
  PidSource pidSource() const { return pid_source_; }
  /// The joint encoder is in use: set, and not left out by the last
  /// CONFIGURE_JOINT (no `encoder2`).
  bool jointEncoderInUse() const { return use2_; }
#endif
#if ROBOSIM_DUAL_ENCODER || ROBOSIM_TEST_MOVE
  /// CONFIGURE_JOINT's encoder2, pid_source and test_move_max (IChannel).
  /// Config while enabled, for an encoder2 without a joint encoder, a ratio
  /// that isn't finite or is 0, or pid_source joint without encoder2;
  /// NotSupported for pid_source joint on an RC servo.
  Result configureExtras(const JointExtras& extras) override;
#endif
  /// The following-error threshold (> 0). Not in protocol v0: a board setting.
  void setFollowingErrorLimit(float limit) { following_limit_ = limit; }
  float followingErrorLimit() const { return following_limit_; }

  // --- motion --------------------------------------------------------------
  /// ENABLE: Faulted while a fault is latched. Otherwise powers the motor and
  /// holds where it is (an enabled channel stops its motion: FakeDevice).
  Result enable() override;
  /// DISABLE: the same as stop(StopMode::Disable).
  void disable() { stop(StopMode::Disable); }
  /// SET_POSITION. `vel_max` caps the speed of this move (> 0; infinity: no cap).
  /// Taken in double, as decoded: the target is checked against the limits
  /// before it is narrowed to float, so a target just past a limit is refused.
  Result setPosition(double pos, double vel_max = INFINITY) override;
  /// SET_VELOCITY. |vel| over limits.vel is refused (Limit), compared in double.
  Result setVelocity(double vel) override;
  /// STOP mode. Decel and Hold do nothing on a disabled channel.
  void stop(StopMode mode) override;
  /// SET_ZERO: the current measured position becomes `pos`. The motor doesn't
  /// move: the setpoint and target shift with it. Invalid for a non-finite pos.
  Result setZero(float pos) override;

  // --- faults ----------------------------------------------------------------
  /// Latch a fault raised outside the channel (watchdog, E-stop, driver) and do
  /// its §6 action: LIMIT → decel; WATCHDOG → the configured stop_mode;
  /// anything else → disable. The first latched fault keeps its code; the
  /// action runs anyway.
  void raiseFault(Fault code) override;
  /// CLEAR_FAULT: drop the latched fault; motion then needs ENABLE again.
  void clearFault() override;
  /// A fault latched since the last call (once per fault), for the device to
  /// report with FAULT. false when there is none.
  bool takeNewFault(Fault& code) override;

  // --- control loop ---------------------------------------------------------
  /// One control tick of `dt` seconds: read the encoder, check faults, step
  /// the trajectory, run the controller, command the motor.
  void update(float dt) override;

  // --- gains (SET_GAINS, ADR-0011) -------------------------------------------
  /// The names setGains() takes: the PidGains fields. Whether the device
  /// offers them to the host is the board's choice (ChannelInfo::gains).
  static const char* const kGainNames[];
  static constexpr uint8_t kGainCount = 4;
  /// New gains by name ("kp", "ki", "kd", "i_max"), enabled or not, all or
  /// none: Invalid for an unknown name or a value that isn't a finite float
  /// >= 0. The others keep their value. The controller keeps its integrator,
  /// clamped to the new i_max; the trajectory, the target and any latched
  /// fault are untouched. CONFIGURE_JOINT's `pid` replaces them all again.
  Result setGains(const GainSetting* gains, uint8_t count) override;
#if ROBOSIM_GET_GAINS
  /// GET_GAINS: kp, ki, kd, i_max (infinite when unbounded) as they are now.
  bool gain(const char* name, float* value) const override;
#endif

#if ROBOSIM_TEST_MOVE
  // --- TEST_MOVE (ADR-0029) ----------------------------------------------------
  Result testMove(double travel, float duty, uint32_t timeout_ms) override;
  bool takeTestMoveDone(TestMoveResult& result) override;
  bool testMoveRunning() const { return tm_running_; }
  float testMoveMax() const { return test_move_max_; }
#endif

  /// ENABLE's channel checks: NoMotor without a motor, Config during a TEST_MOVE.
  Result checkEnable() override;

  // --- state -----------------------------------------------------------------
  bool enabled() const { return enabled_; }
  bool canMove() const {
    return enabled_ && fault_ == Fault::None && !needs_enable_ && !testMoveActive();
  }
  bool needsEnable() const { return needs_enable_; }
  bool homed() const { return homed_; }
  Fault fault() const { return fault_; }
  const Limits& limits() const { return limits_; }
  StopMode stopMode() const { return stop_mode_; }
  const PidGains& gains() const { return gains_; }
  TrajectoryMode mode() const { return traj_.mode(); }
  ChannelState state() const override {
    return {enabled_, homed_, fault_, motor_.capabilities().present()};
  }

  // --- telemetry (as of the last update) ------------------------------------
  /// Measured position (rad or m), after SET_ZERO: the encoder the PID follows.
  float position() const { return pos_; }
  /// `pos2`: the other encoder (the joint encoder, or the motor's when the PID
  /// follows the joint); pos itself without a joint encoder in use.
  float position2() const {
#if ROBOSIM_DUAL_ENCODER
    return pos2_;
#else
    return pos_;
#endif
  }
  /// Measured velocity.
  float velocity() const { return vel_; }
  /// err: trajectory setpoint − measured position (FakeDevice's `err`).
  float error() const { return traj_.position() - pos_; }
  /// out: controller output over the motor's max_output, -1 .. 1.
  float output() const;
  /// The controller output in the motor's unit.
  float rawOutput() const { return u_; }
  /// cur: the motor's current (A), 0 if it has no sensor.
  float current() const { return motor_.current(); }
  /// The trajectory: where the setpoint is, its speed, and where it is going.
  float setpoint() const { return traj_.position(); }
  float setpointVelocity() const { return traj_.velocity(); }
  float target() const { return traj_.target(); }
  /// One of the values above, by Signal (IChannel).
  float telemetry(Signal signal) const override;

 private:
  void measure();
  /// The position the following-error check compares with the setpoint.
  float followedPosition(const MotorCapabilities& caps) const;
  bool testMoveActive() const {
#if ROBOSIM_TEST_MOVE
    return tm_running_;
#else
    return false;
#endif
  }
#if ROBOSIM_TEST_MOVE
  void stepTestMove(float dt);
  void finishTestMove(TestMoveEnd end);
#endif
  void latch(Fault code);
  void doFaultAction(Fault code);
  void setLimits(const Limits& limits);

  /// The limits narrowed to float, for the control loop.
  struct LoopLimits {
    float min, max, vel, acc;
  };

  IMotor& motor_;
  IEncoder& encoder_;
  IController& controller_;
  Trajectory traj_;
  Limits limits_{};
  LoopLimits loop_{static_cast<float>(Limits{}.min), static_cast<float>(Limits{}.max),
                   static_cast<float>(Limits{}.vel), static_cast<float>(Limits{}.acc)};
  PidGains gains_{};
  StopMode stop_mode_ = StopMode::Decel;
  float following_limit_ = kDefaultFollowingErrorLimit;
  float offset_ = 0.0f;  ///< SET_ZERO: added to the encoder's position
  float pos_ = 0.0f;
  float vel_ = 0.0f;
  float u_ = 0.0f;
  Fault fault_ = Fault::None;
  bool fault_new_ = false;
  bool enabled_ = false;
  bool needs_enable_ = false;
  bool homed_ = false;
#if ROBOSIM_DUAL_ENCODER
  IEncoder* encoder2_ = nullptr;
  PidSource pid_source_ = PidSource::Motor;
  bool use2_ = false;     ///< the joint encoder is in use
  float scale2_ = 1.0f;   ///< pos2 = joint encoder × scale2_ + offset2_ (ratio, sign: invert)
  float offset2_ = 0.0f;  ///< SET_ZERO, for the joint encoder
  float pos2_ = 0.0f;     ///< the other encoder (see position2())
#endif
#if ROBOSIM_TEST_MOVE
  float test_move_max_ = 0.0f;  ///< CONFIGURE_JOINT test_move_max; 0: TEST_MOVE refused
  bool tm_running_ = false;
  bool tm_done_ = false;        ///< tm_result_ not taken yet
  float tm_u_ = 0.0f;           ///< the open-loop output
  float tm_travel_ = 0.0f;      ///< |travel|
  float tm_timeout_s_ = 0.0f;
  float tm_elapsed_s_ = 0.0f;
  float tm_start_ = 0.0f;       ///< pos at the start
  float tm_start2_ = 0.0f;      ///< pos2 at the start
  TestMoveResult tm_result_{};
#endif
};

namespace detail {
/// Holds the PidController so it is built before the Channel that refers to it.
struct PidHolder {
  PidController pid;
};
}  // namespace detail

/// A Channel with its own PidController: `PidChannel ch0(motor0, encoder0);`
/// as in HARDWARE_ABSTRACTION.md §6.
class PidChannel : private detail::PidHolder, public Channel {
 public:
  PidChannel(IMotor& motor, IEncoder& encoder)
      : detail::PidHolder(), Channel(motor, encoder, pid) {}
  PidController& controller() { return pid; }
};

}  // namespace robosim
