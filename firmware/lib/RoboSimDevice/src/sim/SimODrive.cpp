#include "SimODrive.h"

#include "../channel/Types.h"
#include "../compat.h"

namespace robosim {

namespace cs = cansimple;

namespace {
float clampAbs(float x, float limit) { return x > limit ? limit : (x < -limit ? -limit : x); }
bool usable(float x) { return isfinite(x) && x >= 0.0f; }
}  // namespace

SimODrive::SimODrive(SimCanBus& bus, uint8_t node_id) : SimODrive(bus, node_id, Config{}, Plant{}) {}

SimODrive::SimODrive(SimCanBus& bus, uint8_t node_id, const Config& config, const Plant& plant)
    : bus_(bus), node_(node_id & 0x3F), config_(config), plant_(plant) {
  bus_.attach(this);
  traj_.reset(0.0f);
}

void SimODrive::onFrame(const CanFrame& f) {
  if (!online_ || f.extended || cs::nodeOf(f.id) != node_) {
    return;
  }
  const uint8_t cmd = cs::cmdOf(f.id);
  ++rx_count_[cmd];
  switch (static_cast<cs::Cmd>(cmd)) {
    case cs::Cmd::SetAxisState: {
      uint32_t requested;
      if (!cs::decodeAxisState(f, &requested)) {
        break;
      }
      if (requested == static_cast<uint32_t>(cs::AxisState::ClosedLoopControl)) {
        if (axis_error_ != 0) {
          axis_error_ |= cs::axis_error::kInvalidState;  // refused: stays IDLE
        } else if (state_ != cs::AxisState::ClosedLoopControl) {
          enterClosedLoop();
        }
      } else if (requested == static_cast<uint32_t>(cs::AxisState::Idle)) {
        enterIdle();
      }
      break;
    }
    case cs::Cmd::SetControllerMode: {
      cs::ControllerMode mode;
      if (cs::decode(f, &mode)) {
        control_ = mode.control;
        input_ = mode.input;
        // A trapezoid starts from where the setpoint is now.
        traj_.reset(pos_sp_);
        traj_done_ = true;
      }
      break;
    }
    case cs::Cmd::SetInputPos: {
      cs::InputPos in;
      if (cs::decode(f, &in) && isfinite(in.pos)) {
        input_pos_ = in.pos;
        vel_ff_ = in.vel_ff;
        if (state_ == cs::AxisState::ClosedLoopControl && input_ == cs::InputMode::TrapTraj) {
          traj_.moveTo(input_pos_);
          traj_done_ = false;
        }
      }
      break;
    }
    case cs::Cmd::SetInputVel: {
      cs::InputVel in;
      if (cs::decode(f, &in) && isfinite(in.vel)) {
        input_vel_ = in.vel;
      }
      break;
    }
    case cs::Cmd::ClearErrors:
      axis_error_ = 0;
      break;
    case cs::Cmd::SetPosGain: {
      float gain;
      if (cs::decodeF32(f, &gain) && usable(gain)) {
        config_.pos_gain = gain;
      }
      break;
    }
    case cs::Cmd::SetVelGains: {
      cs::VelGains gains;
      if (cs::decode(f, &gains) && usable(gains.vel_gain) && usable(gains.vel_integrator_gain)) {
        config_.vel_gain = gains.vel_gain;
        config_.vel_integrator_gain = gains.vel_integrator_gain;
      }
      break;
    }
    case cs::Cmd::SetLimits: {
      cs::DriveLimits limits;
      if (cs::decode(f, &limits) && usable(limits.vel_limit) && usable(limits.current_limit)) {
        config_.vel_limit = limits.vel_limit;
        config_.current_lim = limits.current_limit;
      }
      break;
    }
    case cs::Cmd::GetEncoderEstimates:
      if (f.rtr) {
        send(cs::encoderEstimates(node_, cs::EncoderEstimates{static_cast<float>(pos_), vel_}));
      }
      break;
    case cs::Cmd::GetIq:
      if (f.rtr) {
        const float iq = torque_ / config_.torque_constant;
        send(cs::iq(node_, cs::Iq{iq, iq}));
      }
      break;
    case cs::Cmd::GetVbusVoltage:
      if (f.rtr) {
        send(cs::vbusVoltage(node_, config_.vbus));
      }
      break;
    case cs::Cmd::Heartbeat:
      break;  // another device's, with our id: ignored
  }
}

void SimODrive::enterClosedLoop() {
  state_ = cs::AxisState::ClosedLoopControl;
  input_pos_ = static_cast<float>(pos_);
  input_vel_ = 0.0f;
  vel_ff_ = 0.0f;
  pos_sp_ = static_cast<float>(pos_);
  vel_sp_ = 0.0f;
  integrator_ = 0.0f;
  traj_.reset(static_cast<float>(pos_));
  traj_done_ = true;
}

void SimODrive::enterIdle() {
  state_ = cs::AxisState::Idle;
  torque_ = 0.0f;
  integrator_ = 0.0f;
  vel_sp_ = 0.0f;
}

void SimODrive::injectAxisError(uint32_t error) {
  if (error == 0) {
    return;
  }
  axis_error_ |= error;
  enterIdle();
}

void SimODrive::sendHeartbeat() {
  cs::Heartbeat hb;
  hb.axis_error = axis_error_;
  hb.state = state_;
  hb.motor_error = (axis_error_ & cs::axis_error::kMotorFailed) != 0;
  hb.encoder_error = (axis_error_ & cs::axis_error::kEncoderFailed) != 0;
  hb.controller_error = (axis_error_ & cs::axis_error::kControllerFailed) != 0;
  hb.traj_done = traj_done_;
  send(cs::heartbeat(node_, hb));
}

void SimODrive::step(float dt) {
  if (!(dt > 0.0f)) {
    return;
  }
  loop_carry_ += dt;
  const int n = static_cast<int>((loop_carry_ + kLoopDt * 1e-3f) / kLoopDt);
  for (int i = 0; i < n; ++i) {
    control(kLoopDt);
    move(kLoopDt);
  }
  loop_carry_ -= static_cast<float>(n) * kLoopDt;

  if (!online_) {
    return;
  }
  if (config_.heartbeat_ms > 0) {
    heartbeat_due_ -= dt;
    if (heartbeat_due_ <= 1e-6f) {
      sendHeartbeat();
      heartbeat_due_ += static_cast<float>(config_.heartbeat_ms) * 1e-3f;
      if (heartbeat_due_ <= 0.0f) {
        heartbeat_due_ = static_cast<float>(config_.heartbeat_ms) * 1e-3f;
      }
    }
  }
  if (config_.encoder_ms > 0) {
    encoder_due_ -= dt;
    if (encoder_due_ <= 1e-6f) {
      send(cs::encoderEstimates(node_, cs::EncoderEstimates{static_cast<float>(pos_), vel_}));
      encoder_due_ += static_cast<float>(config_.encoder_ms) * 1e-3f;
      if (encoder_due_ <= 0.0f) {
        encoder_due_ = static_cast<float>(config_.encoder_ms) * 1e-3f;
      }
    }
  }
}

void SimODrive::control(float dt) {
  if (state_ != cs::AxisState::ClosedLoopControl) {
    torque_ = 0.0f;
    return;
  }
  float vel_cmd = 0.0f;
  switch (control_) {
    case cs::ControlMode::PositionControl: {
      float ff = vel_ff_;
      if (input_ == cs::InputMode::TrapTraj) {
        traj_.step(dt, config_.traj_vel_limit, config_.traj_accel_limit);
        pos_sp_ = traj_.position();
        ff = traj_.velocity();
        traj_done_ = traj_.position() == traj_.target() && traj_.velocity() == 0.0f;
      } else {
        pos_sp_ = input_pos_;
      }
      vel_cmd = config_.pos_gain * static_cast<float>(pos_sp_ - pos_) + ff;
      break;
    }
    case cs::ControlMode::VelocityControl:
      if (input_ == cs::InputMode::VelRamp) {
        const float dv = config_.vel_ramp_rate * dt;
        vel_cmd = vel_sp_ + clampAbs(input_vel_ - vel_sp_, dv);
      } else {
        vel_cmd = input_vel_;
      }
      pos_sp_ = static_cast<float>(pos_);
      break;
    case cs::ControlMode::TorqueControl:
    case cs::ControlMode::VoltageControl:
    default:
      torque_ = 0.0f;  // not simulated
      return;
  }
  vel_sp_ = clampAbs(vel_cmd, config_.vel_limit);

  // The velocity loop, with the ODrive's anti-windup (bleed the integrator
  // while the torque is limited).
  const float err = vel_sp_ - vel_;
  const float t_max = config_.current_lim * config_.torque_constant;
  const float raw = config_.vel_gain * err + integrator_;
  torque_ = clampAbs(raw, t_max);
  if (torque_ != raw) {
    integrator_ *= 0.99f;
  } else {
    integrator_ += config_.vel_integrator_gain * err * dt;
  }
}

void SimODrive::move(float dt) {
  if (blocked_) {
    vel_ = 0.0f;
    return;
  }
  const float w = vel_ * kTwoPi;  // rad/s
  if (w == 0.0f && fabs(torque_) <= plant_.friction) {
    return;  // stiction holds it
  }
  const float dir = w != 0.0f ? (w > 0.0f ? 1.0f : -1.0f) : (torque_ > 0.0f ? 1.0f : -1.0f);
  const float acc = (torque_ - plant_.damping * w - plant_.friction * dir) / plant_.inertia;
  float w_new = w + acc * dt;
  if (w != 0.0f && (w_new > 0.0f) != (w > 0.0f)) {
    w_new = 0.0f;  // friction stopped it this step
  }
  pos_ += static_cast<double>(0.5f * (w + w_new) * dt / kTwoPi);
  vel_ = w_new / kTwoPi;
}

}  // namespace robosim
