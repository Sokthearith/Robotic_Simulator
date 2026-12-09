// ODriveChannel: a channel whose control loop runs in an ODrive 0.5.x, reached
// over CAN with CANSimple (ADR-0014, HARDWARE_ABSTRACTION.md §6 "A channel
// that delegates its loop").
//
// To the device and the host it is a channel like any other (IChannel): the
// same limits, trajectory, faults, STOP modes and telemetry as Channel, so it
// passes the same conformance suite. What differs is where the loop runs:
//
//   RoboSimDevice ──IChannel──> ODriveChannel ──ODriveBus──> ICanBus ──CAN──> ODrive
//     (protocol v0)              (this board: limits,        (TWAI, MCP2515     (its own
//                                 trajectory, faults,         or SimCanBus)      8 kHz loop)
//                                 watchdog, STOP)
//
// Units: the channel works at the MOTOR shaft in rad, rad/s (the ODrive's
// turns × 2π). A gearbox is the backend mapping's gear_ratio, like any joint.
//
// How it drives the ODrive: POSITION_CONTROL with PASSTHROUGH input, always
// (ADR-0014 amendment D2, 2026-12-08):
// - every stream period (5 ms) while moving, every setpoint period (10 ms) at
//   rest, and at once when a move starts or ends, one Set_Input_Pos: the
//   channel's own trapezoid (Trajectory, as in Channel) taken stream_lead_ms
//   ahead, with its speed as vel_ff (torque_ff 0). At rest that is the
//   target and vel_ff 0. A stream that stops (the ESP32 dies, the CAN cable
//   comes loose) leaves the drive holding a position next to the last one,
//   never running at an old speed; vel_ff keeps the steps of the input
//   position from rippling the speed (about ±1.5 % at 5 ms, pos_gain 40).
// - ENABLE, in this order, each frame sent only after the one before it was
//   queued (resumed next tick if the queue was full): Set_Input_Vel 0,
//   Set_Input_Pos(here), Set_Controller_Mode(POSITION, PASSTHROUGH),
//   Set_Limits(limits.vel × vel_limit_margin, current_limit), then
//   Set_Axis_State CLOSED_LOOP_CONTROL. The position goes before the mode,
//   so the drive never runs a position loop on a stale input position, and
//   the ODrive clamps the speed itself. The mode is never switched again.
//   Only for a drive that answers: checkEnable() refuses ENABLE (DRIVER)
//   without a heartbeat in heartbeat_timeout_ms or with an axis error, and
//   (CONFIG) while Config::current_limit is 0, "not set".
// - STOP disable, and every fault but LIMIT: Set_Axis_State IDLE at once
//   (in the same call, so within one control tick), after dropping this
//   node's frames still queued (ICanBus::dropPending): with no node to
//   acknowledge, a held CLOSED_LOOP would reach an unpowered drive at
//   power-up, ahead of the IDLE. LIMIT decelerates and
//   holds (as Channel). WATCHDOG does the configured stop_mode, as every
//   channel (DEVICE_PROTOCOL.md §6; ADR-0014 amendment D1): decel ramps down
//   and holds in closed loop, disable puts the axis IDLE.
// - While disabled it keeps the axis IDLE: an IDLE that couldn't be queued is
//   retried every tick, and a heartbeat that still says CLOSED_LOOP gets
//   another IDLE.
// - Feedback: Get_Encoder_Estimates (remote frame) every feedback period,
//   Get_Iq every current period. An ODrive set to send its estimates
//   itself (encoder_rate_ms) is seen doing so (an estimate nobody asked
//   for), and then isn't asked while they keep coming. Between replies the position is extrapolated with the last
//   velocity (at most kMaxExtrapolationMs), so the following error and the
//   limits don't see a stale reading.
//
// DRIVER (the fault code of ADR-0014): latched, axis IDLE, when
// - a heartbeat carries a non-zero axis error (while enabled, or a new error
//   while disabled),
// - no heartbeat for heartbeat_timeout_ms (500 ms) while enabled,
// - no encoder estimate for heartbeat_timeout_ms while enabled,
// - the axis isn't in CLOSED_LOOP_CONTROL heartbeat_timeout_ms after ENABLE,
//   or leaves it while enabled,
// - the CAN bus is off,
// - the drive restarted (SAFETY.md rule 8): a heartbeat after more than
//   heartbeat_timeout_ms of silence, or an axis error that cleared without a
//   Clear_Errors. Its encoder count started over, so the channel also forgets
//   SET_ZERO (homed false, offset 0) and the gains it sent: home again.
// CLEAR_FAULT also sends Clear_Errors to the ODrive.
//
// Gains (SET_GAINS, ADR-0011): "pos_gain", "vel_gain", "vel_integrator_gain",
// in the ODrive's own units ((turns/s)/turn, Nm/(turns/s), Nm/turn), sent as
// Set_Pos_Gain (pos_gain) and Set_Vel_Gains (the other two, always together).
// CANSimple 0.5 can't read gains back, so the channel only sends values it
// knows: the ones a SET_GAINS named, and Config's when Config::gains_known
// says they are the drive's (copied from odrivetool). A SET_GAINS that would
// have to send a value it doesn't know (vel_gain alone, before the
// integrator gain is known) is refused (INVALID) and sends nothing; one full
// set makes every later partial one possible. A frame none of whose values
// was named or known isn't sent. CONFIGURE_JOINT's `pid` is ignored (the
// ODrive's loop isn't a PID with kp, ki, kd).
//
// Several channels share one bus through an ODriveBus, which hands each
// received frame to the channel of its node id. Every update() first reads
// the bus, so whichever channel runs first in a tick reads it for all. The
// ODriveChannel(ICanBus&, node_id) constructor finds or makes that ODriveBus
// itself, in a fixed pool of ODriveBus::kMaxBuses (static storage, no heap):
// a board then only declares the CAN bus and the channels.
//
// No heap, no Arduino headers: pure C++ (it builds everywhere; it is tested
// on the PC against SimCanBus + SimODrive). Threading: as Channel, every call
// under the board lock, which also serialises the CAN bus (ICanBus's rule).
#pragma once

#include <stdint.h>

#include "../can/ICanBus.h"
#include "../channel/IChannel.h"
#include "../channel/IEncoder.h"
#include "../channel/Trajectory.h"
#include "../channel/Types.h"
#include "../device/ChannelInfo.h"
#include "CanSimple.h"

namespace robosim {

class ODriveChannel;

/// One CAN bus with ODrives on it. Owns nothing: the ICanBus and the channels
/// live elsewhere (static storage on a board).
class ODriveBus {
 public:
  /// ODrives (channels) on one bus.
  static constexpr uint8_t kMaxAxes = 8;
  /// Frames read per service(), so a flooded bus can't stall the control tick.
  static constexpr uint8_t kMaxFramesPerService = 32;

  explicit ODriveBus(ICanBus& can) : can_(can) {}
  ODriveBus(const ODriveBus&) = delete;
  ODriveBus& operator=(const ODriveBus&) = delete;

  /// Buses ODriveBus::of() can serve.
  static constexpr uint8_t kMaxBuses = 2;

  /// The shared ODriveBus of `can`: the one already serving it, or a free
  /// slot of the pool (one whose channels are all gone). nullptr: the pool is
  /// full. Used by ODriveChannel(ICanBus&, node_id).
  static ODriveBus* of(ICanBus& can);

  /// Start the CAN controller, once (ODriveChannel::begin() calls it); a bus
  /// the caller already started (healthy) isn't started again. Later calls
  /// return the first call's answer.
  bool begin();
  /// Read the waiting frames and hand each to the channel of its node id.
  /// Every ODriveChannel::update() calls it first.
  void service();

  ICanBus& can() { return can_; }
  const ICanBus& can() const { return can_; }
  uint8_t axisCount() const { return count_; }
  /// Data frames for no attached node (other devices on the bus).
  uint32_t unclaimed() const { return unclaimed_; }

 private:
  friend class ODriveChannel;
  /// The channel's index on this bus (staggers the channels' frames), or -1:
  /// full, or the node id is taken.
  int attach(ODriveChannel* channel);
  void detach(ODriveChannel* channel);

  ICanBus& can_;
  ODriveChannel* channels_[kMaxAxes] = {};
  uint8_t count_ = 0;
  uint32_t unclaimed_ = 0;
  bool begun_ = false;
  bool begin_ok_ = false;
};

class ODriveChannel : public IChannel {
 public:
  struct Config {
    /// Set_Input_Pos while enabled and at rest, every period (100 Hz).
    uint16_t setpoint_period_ms = 10;
    /// Set_Input_Pos while the trajectory moves (200 Hz). The input position
    /// stays put between two frames while the motor moves on, so the speed
    /// ripples by about pos_gain × v × period / 2 before the velocity loop
    /// smooths it: ±1.5 % at 5 ms, ±4 % at 10 ms (simulated, pos_gain 20).
    uint16_t stream_period_ms = 5;
    /// Get_Encoder_Estimates requests (100 Hz).
    uint16_t feedback_period_ms = 10;
    /// Get_Iq requests, for `cur` (10 Hz); 0: never.
    uint16_t current_period_ms = 100;
    /// No heartbeat (or no encoder estimate) for this long while enabled → DRIVER.
    uint16_t heartbeat_timeout_ms = 500;
    /// |setpoint − measured| above this (rad, motor) → FOLLOWING_ERROR.
    float following_error_limit = 0.5f;
    /// How far ahead of the trajectory the streamed position is taken: half
    /// a stream period (the input stays put for one) plus the frame's trip.
    uint16_t stream_lead_ms = 4;
    /// Set_Limits at ENABLE: vel_limit = limits.vel × this (turns/s at the
    /// motor), so the ODrive clamps a runaway itself; above 1.2 × limits.vel
    /// the channel already latches LIMIT.
    float vel_limit_margin = 1.25f;
    /// Set_Limits at ENABLE: the ODrive's current limit (A). It replaces
    /// motor.config.current_lim, so set it to the drive's own value or lower
    /// (SAFETY.md §3: low on the bench). 0, the default, means "not set":
    /// ENABLE is refused (NACK CONFIG) until it is, as an E-stop pin that
    /// isn't wired refuses it.
    float current_limit = 0.0f;
    /// The gains the ODrive is configured with (odrivetool); 0.5.x defaults.
    float pos_gain = 20.0f;                   ///< (turns/s)/turn
    float vel_gain = 1.0f / 6.0f;             ///< Nm/(turns/s)
    float vel_integrator_gain = 1.0f / 3.0f;  ///< Nm/turn
    /// true: the three gains above are the drive's own (copied from
    /// odrivetool), so a SET_GAINS may name only some of them. false: the
    /// first SET_GAINS that needs an unnamed one is refused.
    bool gains_known = false;
  };

  /// What the channel does with the ODrive right now (POSITION_CONTROL
  /// whenever enabled).
  enum class Phase : uint8_t {
    Off,     ///< disabled: the axis is (being put) IDLE
    Hold,    ///< the trajectory at rest: Set_Input_Pos(target, vel_ff 0)
    Stream,  ///< the trajectory moving: Set_Input_Pos(ahead, vel_ff)
  };

  /// Measured |vel| above this × limits.vel is a LIMIT fault (as Channel).
  static constexpr float kOverspeedFactor = 1.2f;
  /// The longest the position is extrapolated past the last estimate.
  static constexpr uint32_t kMaxExtrapolationMs = 50;
  /// The SET_GAINS names, in the ODrive's units.
  static const char* const kGainNames[];
  static constexpr uint8_t kGainCount = 3;

  /// The ODrive at `node_id` (0..63) on `bus`, through the bus's shared
  /// ODriveBus (ODriveBus::of). The usual form on a board.
  ODriveChannel(ICanBus& bus, uint8_t node_id);
  ODriveChannel(ICanBus& bus, uint8_t node_id, const Config& config);
  /// The same through an ODriveBus the caller owns (the tests).
  ODriveChannel(ODriveBus& bus, uint8_t node_id);
  ODriveChannel(ODriveBus& bus, uint8_t node_id, const Config& config);
  /// Leaves the bus (its node id is free again). Not virtual: IChannel's
  /// destructor is protected, a channel is never deleted through it.
  ~ODriveChannel();
  ODriveChannel(const ODriveChannel&) = delete;
  ODriveChannel& operator=(const ODriveChannel&) = delete;

  /// CAPABILITIES for this channel (ADR-0014): motor ["odrive_can"], encoder
  /// ["odrive"], control position and velocity, telemetry pos, vel, err, cur,
  /// gains pos_gain, vel_gain, vel_integrator_gain, max_rate_hz 8000 (the
  /// ODrive's loop). CONFIGURE_JOINT's `motor.node_id`, when given, must be
  /// this channel's node id (else NACK CONFIG).
  ChannelInfo channelInfo();

  // --- IChannel ------------------------------------------------------------------
  /// Starts the bus (ODriveBus::begin) and sends IDLE (SAFETY.md rule 1: a
  /// drive left in closed loop by an earlier run stops). false: the bus didn't
  /// start, or the node id is taken on this bus.
  bool begin() override;
  /// Limits and stop_mode; refused while enabled. `pid` is ignored.
  Result configure(const Limits& limits, const PidGains* pid, StopMode stop_mode) override;
  /// ENABLE: checkEnable() first, then velocity 0, the position to hold,
  /// the mode, Set_Limits and CLOSED_LOOP (each queued after the one before).
  Result enable() override;
  /// Refuses ENABLE (nothing is sent) when: a fault is latched (Faulted);
  /// Config::current_limit isn't set (Config); the bus is down, or the drive
  /// hasn't sent a heartbeat within heartbeat_timeout_ms, or its last one
  /// carries an axis error (each latches DRIVER: Faulted); a Clear_Errors
  /// isn't confirmed by a heartbeat yet (NotEnabled). refusal() says which.
  Result checkEnable() override;
  const char* refusal() const override { return refusal_[0] != '\0' ? refusal_ : nullptr; }
  Result setPosition(double pos, double vel_max) override;
  Result setVelocity(double vel) override;
  void stop(StopMode mode) override;
  void update(float dt) override;
  Result setZero(float pos) override;
  void raiseFault(Fault code) override;
  void clearFault() override;
  bool takeNewFault(Fault& code) override;
  ChannelState state() const override { return {enabled_, homed_, fault_, true}; }
  float telemetry(Signal signal) const override;
  Result setGains(const GainSetting* gains, uint8_t count) override;
#if ROBOSIM_GET_GAINS
  /// GET_GAINS: the gains the drive has as far as the channel knows (last
  /// sent, or Config's with gains_known); an unknown one is left out.
  bool gain(const char* name, float* value) const override;
#endif
#if ROBOSIM_DUAL_ENCODER || ROBOSIM_TEST_MOVE
  /// encoder2 (with a joint encoder set) and test_move_max are taken;
  /// pid_source joint is NotSupported: the ODrive's loop follows its own
  /// encoder. TEST_MOVE itself is NotSupported (IChannel's default).
  Result configureExtras(const JointExtras& extras) override;
#endif

#if ROBOSIM_DUAL_ENCODER
  // --- a joint encoder read by the board (Phase 7, ADR-0025) ---------------------
  /// A second encoder on the joint, read by this board (the owner's bench: an
  /// encoder after the HT-32's gearbox). It only reports `pos2` (and its
  /// health: ENCODER); the ODrive's loop still follows its own encoder.
  /// Before begin(). The ChannelInfo must list its type in `encoder2` and
  /// should list the telemetry field pos2 (channelInfo() does, when it is set).
  void setJointEncoder(IEncoder* encoder);
  IEncoder* jointEncoder() const { return encoder2_; }
  /// pos2: the joint encoder × its ratio, after SET_ZERO; pos without one in use.
  float position2() const { return use2_ ? pos2_ : pos_; }
#endif

  // --- settings -------------------------------------------------------------------
  void setFollowingErrorLimit(float limit) { config_.following_error_limit = limit; }
  const Config& config() const { return config_; }

  // --- state ----------------------------------------------------------------------
  uint8_t nodeId() const { return node_; }
  bool enabled() const { return enabled_; }
  bool canMove() const { return enabled_ && fault_ == Fault::None && !needs_enable_; }
  Fault fault() const { return fault_; }
  bool homed() const { return homed_; }
  const Limits& limits() const { return limits_; }
  StopMode stopMode() const { return stop_mode_; }
  Phase phase() const { return phase_; }
  /// A heartbeat within heartbeat_timeout_ms.
  bool online() const;
  /// The last heartbeat's axis state and axis error.
  cansimple::AxisState axisState() const { return hb_state_; }
  uint32_t axisError() const { return hb_error_; }
  /// Drive restarts seen (a heartbeat after silence, an error cleared alone).
  uint32_t restarts() const { return restarts_; }
  /// The ENABLE frames still to queue (0: all sent).
  bool enabling() const { return enable_step_ < kEnableSteps; }
  /// The gains last sent (or Config's).
  float posGain() const { return gains_[0]; }
  float velGain() const { return gains_[1]; }
  float velIntegratorGain() const { return gains_[2]; }

  // --- telemetry (as of the last update) --------------------------------------------
  float position() const { return pos_; }   ///< rad at the motor, after SET_ZERO
  float velocity() const { return vel_; }   ///< rad/s
  float current() const { return iq_; }     ///< A (Iq measured)
  float error() const { return traj_.position() - pos_; }
  float setpoint() const { return traj_.position(); }
  float setpointVelocity() const { return traj_.velocity(); }
  float target() const { return traj_.target(); }

 private:
  friend class ODriveBus;

  ODriveChannel(ODriveBus* bus, uint8_t node_id, const Config& config);

  /// CONFIGURE_JOINT's motor object: node_id must match.
  class NodeCheck : public IDriverSettings {
   public:
    explicit NodeCheck(const ODriveChannel& channel) : channel_(channel) {}
    bool configure(const char* motor, const char* encoder) override;
    const char* refusal() const override { return reason_; }

   private:
    const ODriveChannel& channel_;
    char reason_[72] = {};
  };

  /// A countdown that fires every `period` µs (0: never).
  struct Every {
    int32_t wait_us = 0;
    bool due(uint32_t step_us, uint32_t period_us);
  };

  // Frames from the bus (ODriveBus::service).
  void onFrame(const CanFrame& frame);

  bool send(const CanFrame& frame);
  /// Drop this node's frames still queued (ICanBus::dropPending), then IDLE:
  /// a CLOSED_LOOP held for a silent drive never reaches it after IDLE.
  void sendIdle();
  Result refuse(Result r, const char* why);
  bool sendIdleFrame();
  /// Queue the ENABLE frames from enable_step_ on; true when all are queued.
  bool sendEnable();
  bool sendSetpoint(uint32_t step_us, float dt);
  void sendGains();
  void onRestart();
  void requestFeedback(uint32_t step_us);
  void keepIdle();
  void command(uint32_t step_us, float dt);
  void checkDrive();
  void measure();
  bool trajectoryMoving() const;
  float toTurns(float rad) const { return (rad - offset_) / kTwoPi; }

  void latch(Fault code);
  void doFaultAction(Fault code);
  void setLimits(const Limits& limits);

  struct LoopLimits {
    float min, max, vel, acc;
  };

  ODriveBus* bus_;  ///< nullptr: ODriveBus::of() found no free slot (begin() fails)
  const uint8_t node_;
  Config config_;
  NodeCheck node_check_{*this};
  int index_ = -1;  ///< on bus_, or -1 when not attached

  // The channel (as Channel)
  Trajectory traj_;
  Limits limits_{};
  LoopLimits loop_{static_cast<float>(Limits{}.min), static_cast<float>(Limits{}.max),
                   static_cast<float>(Limits{}.vel), static_cast<float>(Limits{}.acc)};
  StopMode stop_mode_ = StopMode::Decel;
  Fault fault_ = Fault::None;
  bool fault_new_ = false;
  bool enabled_ = false;
  bool needs_enable_ = false;
  bool homed_ = false;
  float offset_ = 0.0f;  ///< SET_ZERO: rad added to the ODrive's position
  float pos_ = 0.0f;     ///< rad, extrapolated to now
  float vel_ = 0.0f;     ///< rad/s
  float iq_ = 0.0f;      ///< A
  float gains_[kGainCount];
#if ROBOSIM_DUAL_ENCODER
  IEncoder* encoder2_ = nullptr;
  bool use2_ = false;     ///< the joint encoder is in use
  float scale2_ = 1.0f;   ///< encoder2 ratio, negated by invert
  float offset2_ = 0.0f;  ///< SET_ZERO, for the joint encoder
  float pos2_ = 0.0f;
#endif

  // The ODrive's side
  static constexpr uint8_t kEnableSteps = 5;
  Phase phase_ = Phase::Off;
  uint8_t enable_step_ = kEnableSteps;  ///< the next ENABLE frame to queue
  bool idle_pending_ = false;           ///< IDLE wanted but not queued yet
  bool setpoint_pending_ = false;       ///< a Set_Input_Pos not queued yet
  bool pos_gain_pending_ = false;       ///< Set_Pos_Gain of a SET_GAINS not queued yet
  bool vel_gains_pending_ = false;      ///< Set_Vel_Gains of a SET_GAINS not queued yet
  bool known_[kGainCount];              ///< gains_[k] is the drive's value
  bool clear_sent_ = false;             ///< Clear_Errors sent, its effect not seen yet
  uint8_t hb_since_clear_ = 0;          ///< heartbeats since that Clear_Errors (saturating)
  bool restart_ = false;                ///< a heartbeat after a silence: handle it
  uint32_t restarts_ = 0;
  float hold_turns_ = 0.0f;  ///< the position ENABLE holds
  char refusal_[96] = {};    ///< why the last checkEnable() / setGains() refused

  // Time (µs, counted in update() steps)
  uint32_t since_heartbeat_us_ = 0;  ///< saturating
  uint32_t since_estimate_us_ = 0;   ///< saturating
  uint32_t since_enable_us_ = 0;     ///< saturating
  Every setpoint_timer_;
  Every feedback_timer_;
  Every current_timer_;

  // Feedback
  bool hb_seen_ = false;
  bool hb_new_ = false;  ///< a heartbeat since the last checkDrive()
  uint32_t hb_error_ = 0;
  uint32_t reported_error_ = 0;  ///< the axis error last latched (or 0)
  cansimple::AxisState hb_state_ = cansimple::AxisState::Undefined;
  bool est_seen_ = false;
  bool est_requested_ = false;  ///< a Get_Encoder_Estimates request without its reply yet
  bool est_cyclic_ = false;     ///< estimates came unasked: the drive sends them itself
  float est_turns_ = 0.0f;
  float est_vel_turns_ = 0.0f;
};

}  // namespace robosim
