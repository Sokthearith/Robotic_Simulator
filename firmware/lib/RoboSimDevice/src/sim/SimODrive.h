// SimODrive: one simulated ODrive 0.5.x axis on a SimCanBus (CANSimple), for
// the native tests and `native_device --odrive N` (P5-T11). Not a model of
// any particular motor: a plausible one, so the channel code meets the same
// frames, states, timings and errors it meets on the owner's bench (an MKS
// ODrive Mini, firmware 0.5.x).
//
// What it does, in the ODrive's units (turns, turns/s, Nm, A) at the motor:
// - States IDLE and CLOSED_LOOP_CONTROL. A Set_Axis_State to CLOSED_LOOP
//   with an axis error latched is refused (the axis stays IDLE and
//   INVALID_STATE is added, as the ODrive does); other states are ignored.
//   Entering CLOSED_LOOP takes the present position as input_pos and sets
//   input_vel 0, so the motor doesn't jump.
// - Controller modes: POSITION_CONTROL with PASSTHROUGH or TRAP_TRAJ, and
//   VELOCITY_CONTROL with PASSTHROUGH or VEL_RAMP. TORQUE and VOLTAGE control
//   are not simulated: the motor then gets no torque.
// - A cascaded loop like the ODrive's at 8 kHz: vel_setpoint = pos_gain ·
//   (pos_setpoint − pos) + vel_ff, clamped to vel_limit; torque = vel_gain ·
//   (vel_setpoint − vel) + integrator, clamped to current_lim · torque_constant.
//   The trapezoid uses traj accel_limit for both acceleration and deceleration.
// - The motor: inertia, viscous damping and Coulomb friction; it coasts in IDLE.
// - Heartbeat every heartbeat_ms (default 100 ms, as 0.5.x), cyclic encoder
//   estimates every encoder_ms (default off), replies to the Get_* remote frames.
// - Fault hooks: injectAxisError() (the axis goes IDLE and the heartbeat
//   carries the error), setOnline(false) (the CAN link is gone: no
//   heartbeats, no replies, commands not heard; the axis carries on as it
//   was, as a real ODrive with its watchdog off does), setBlocked() (the
//   shaft stops: a collision).
#pragma once

#include <stdint.h>

#include "../channel/Trajectory.h"
#include "../odrive/CanSimple.h"
#include "SimCanBus.h"

namespace robosim {

class SimODrive : public SimCanNode {
 public:
  /// The ODrive's own settings (odrivetool names), 0.5.x defaults where it has them.
  struct Config {
    float pos_gain = 20.0f;              ///< (turns/s)/turn
    float vel_gain = 1.0f / 6.0f;        ///< Nm/(turns/s)
    float vel_integrator_gain = 1.0f / 3.0f;  ///< Nm/turn
    float vel_limit = 2.0f;              ///< turns/s (controller.config.vel_limit)
    float vel_ramp_rate = 1.0f;          ///< turns/s² (VEL_RAMP)
    float traj_vel_limit = 2.0f;         ///< turns/s (trap_traj.config.vel_limit)
    float traj_accel_limit = 0.5f;       ///< turns/s² (accel and decel)
    float current_lim = 10.0f;           ///< A
    float torque_constant = 0.04f;       ///< Nm/A
    float vbus = 24.0f;                  ///< V
    uint32_t heartbeat_ms = cansimple::kDefaultHeartbeatMs;  ///< 0: off
    uint32_t encoder_ms = 0;             ///< cyclic Get_Encoder_Estimates; 0: off
  };
  /// The motor and its load.
  struct Plant {
    float inertia = 1e-4f;   ///< kg·m² at the motor
    float damping = 1e-4f;   ///< Nm/(rad/s)
    float friction = 2e-3f;  ///< Nm, Coulomb
  };

  static constexpr float kLoopDt = 1.0f / 8000.0f;  ///< the ODrive's control loop

  SimODrive(SimCanBus& bus, uint8_t node_id);
  SimODrive(SimCanBus& bus, uint8_t node_id, const Config& config, const Plant& plant);
  SimODrive(const SimODrive&) = delete;
  SimODrive& operator=(const SimODrive&) = delete;

  // SimCanNode
  void onFrame(const CanFrame& frame) override;
  void step(float dt) override;

  // --- fault hooks ----------------------------------------------------------
  /// Latch an axis error (cansimple::axis_error bits): the axis goes IDLE.
  void injectAxisError(uint32_t error);
  /// false: the ODrive is gone (unpowered, unplugged): it neither sends nor listens.
  void setOnline(bool online) { online_ = online; }
  void setBlocked(bool blocked) { blocked_ = blocked; }
  /// Turn the shaft by hand (only meaningful while IDLE).
  void setPosition(float turns) { pos_ = turns; }

  // --- state, for tests ---------------------------------------------------------
  uint8_t nodeId() const { return node_; }
  cansimple::AxisState state() const { return state_; }
  uint32_t axisError() const { return axis_error_; }
  cansimple::ControlMode controlMode() const { return control_; }
  cansimple::InputMode inputMode() const { return input_; }
  float position() const { return static_cast<float>(pos_); }  ///< turns
  float velocity() const { return vel_; }  ///< turns/s
  float inputPos() const { return input_pos_; }
  float inputVel() const { return input_vel_; }
  float posSetpoint() const { return pos_sp_; }
  float velSetpoint() const { return vel_sp_; }
  float torque() const { return torque_; }  ///< Nm
  bool trajDone() const { return traj_done_; }
  const Config& config() const { return config_; }
  Config& config() { return config_; }
  /// Frames received for this node, by command (0..31), for tests.
  uint32_t received(cansimple::Cmd cmd) const { return rx_count_[static_cast<uint8_t>(cmd)]; }

 private:
  void control(float dt);
  void move(float dt);
  void enterClosedLoop();
  void enterIdle();
  void send(const CanFrame& frame) { bus_.sendFromNode(frame); }
  void sendHeartbeat();

  SimCanBus& bus_;
  uint8_t node_;
  Config config_;
  Plant plant_;
  Trajectory traj_;
  cansimple::AxisState state_ = cansimple::AxisState::Idle;
  cansimple::ControlMode control_ = cansimple::ControlMode::PositionControl;
  cansimple::InputMode input_ = cansimple::InputMode::Passthrough;
  uint32_t axis_error_ = 0;
  float input_pos_ = 0.0f;
  float input_vel_ = 0.0f;
  float vel_ff_ = 0.0f;
  float pos_sp_ = 0.0f;
  float vel_sp_ = 0.0f;
  float integrator_ = 0.0f;
  float torque_ = 0.0f;
  // A double: at 8 kHz a slow creep moves less than a float's resolution per
  // step, and a float position would stall short of the setpoint.
  double pos_ = 0.0;
  float vel_ = 0.0f;
  float loop_carry_ = 0.0f;  ///< time not yet run by the 8 kHz loop
  float heartbeat_due_ = 0.0f;
  float encoder_due_ = 0.0f;
  bool traj_done_ = true;
  bool online_ = true;
  bool blocked_ = false;
  uint32_t rx_count_[32] = {};
};

}  // namespace robosim
