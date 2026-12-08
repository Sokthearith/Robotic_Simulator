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
// How it drives the ODrive (one controller mode at a time, PASSTHROUGH input):
// - holding still (enabled, the trajectory at rest): POSITION_CONTROL,
//   Set_Input_Pos(hold) every setpoint period; the ODrive's position loop
//   (pos_gain) holds it;
// - moving (SET_POSITION, SET_VELOCITY, a decel stop): the channel's own
//   trapezoid (Trajectory, as in Channel) runs here at the control rate and
//   reaches the ODrive as VELOCITY_CONTROL, Set_Input_Vel every setpoint
//   period: the setpoint's average speed over the next period (taken
//   stream_lead_ms ahead, for the frame's trip and the velocity loop), plus
//   stream_gain × (setpoint − measured) so the position doesn't drift. At the
//   end of the move it switches back to holding the target.
//   Why not Set_Input_Pos while moving: an input position that only changes
//   every 10 ms makes the ODrive's position loop ripple by pos_gain × v × T
//   (10 % of the speed at the defaults), and the trapezoid's own limits
//   (vel, acc, a move's vel_max) can't be set over CANSimple 0.5.
// - ENABLE: Set_Input_Vel 0 first, then the mode, Set_Input_Pos(here) and
//   Set_Axis_State CLOSED_LOOP_CONTROL, so the motor can't jump to an old target.
// - STOP disable, and every fault but LIMIT: Set_Axis_State IDLE at once
//   (in the same call, so within one control tick). LIMIT decelerates and
//   holds (as Channel). WATCHDOG does the configured stop_mode, as every
//   channel (DEVICE_PROTOCOL.md §6): IDLE with stop_mode disable.
// - While disabled it keeps the axis IDLE: an IDLE that couldn't be queued is
//   retried every tick, and a heartbeat that still says CLOSED_LOOP gets
//   another IDLE.
// - Feedback: Get_Encoder_Estimates (remote frame) every feedback period,
//   Get_Iq every current period; cyclic estimates the ODrive sends on its own
//   are used too. Between replies the position is extrapolated with the last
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
// - the CAN bus is off.
// CLEAR_FAULT also sends Clear_Errors to the ODrive.
//
// Gains (SET_GAINS, ADR-0011): "pos_gain", "vel_gain", "vel_integrator_gain",
// in the ODrive's own units ((turns/s)/turn, Nm/(turns/s), Nm/turn). Every
// SET_GAINS sends exactly one Set_Pos_Gain and one Set_Vel_Gains with the
// whole set. CANSimple 0.5 can't read gains back, so the channel starts from
// Config's values: set them to what the ODrive is configured with (odrivetool),
// or a partial SET_GAINS changes the others too. CONFIGURE_JOINT's `pid` is
// ignored (the ODrive's loop isn't a PID with kp, ki, kd).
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
    /// Set_Input_Pos / Set_Input_Vel while enabled, every period (100 Hz).
    uint16_t setpoint_period_ms = 10;
    /// Get_Encoder_Estimates requests (100 Hz).
    uint16_t feedback_period_ms = 10;
    /// Get_Iq requests, for `cur` (10 Hz); 0: never.
    uint16_t current_period_ms = 100;
    /// No heartbeat (or no encoder estimate) for this long while enabled → DRIVER.
    uint16_t heartbeat_timeout_ms = 500;
    /// |setpoint − measured| above this (rad, motor) → FOLLOWING_ERROR.
    float following_error_limit = 0.5f;
    /// 1/s: the position correction added to the streamed velocity.
    float stream_gain = 5.0f;
    /// How far ahead of the setpoint the streamed velocity is taken: about
    /// the frame's trip plus the ODrive's velocity-loop lag (J / vel_gain).
    uint16_t stream_lead_ms = 5;
    /// The gains the ODrive is configured with (odrivetool); 0.5.x defaults.
    float pos_gain = 20.0f;                   ///< (turns/s)/turn
    float vel_gain = 1.0f / 6.0f;             ///< Nm/(turns/s)
    float vel_integrator_gain = 1.0f / 3.0f;  ///< Nm/turn
  };

  /// What the channel does with the ODrive right now.
  enum class Phase : uint8_t {
    Off,     ///< disabled: the axis is (being put) IDLE
    Hold,    ///< POSITION_CONTROL, holding a position
    Stream,  ///< VELOCITY_CONTROL, streaming the trajectory's speed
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
  Result enable() override;
  Result setPosition(double pos, double vel_max) override;
  Result setVelocity(double vel) override;
  void stop(StopMode mode) override;
  void update(float dt) override;
  Result setZero(float pos) override;
  void raiseFault(Fault code) override;
  void clearFault() override;
  bool takeNewFault(Fault& code) override;
  ChannelState state() const override { return {enabled_, homed_, fault_}; }
  float telemetry(Signal signal) const override;
  Result setGains(const GainSetting* gains, uint8_t count) override;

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
  void sendIdle();
  void sendEnable();
  bool sendMode(Phase phase);
  void sendHold();
  void sendStream(uint32_t step_us, float dt);
  void sendGains();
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

  // The ODrive's side
  Phase phase_ = Phase::Off;
  Phase mode_sent_ = Phase::Off;  ///< the controller mode the ODrive was last sent (Off: unknown)
  bool idle_pending_ = false;     ///< IDLE wanted but not queued yet
  bool enable_pending_ = false;   ///< the ENABLE frames not all queued yet
  bool pos_gain_pending_ = false;   ///< Set_Pos_Gain of a SET_GAINS not queued yet
  bool vel_gains_pending_ = false;  ///< Set_Vel_Gains of a SET_GAINS not queued yet
  float hold_turns_ = 0.0f;       ///< the position Hold sends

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
  float est_turns_ = 0.0f;
  float est_vel_turns_ = 0.0f;
};

}  // namespace robosim
