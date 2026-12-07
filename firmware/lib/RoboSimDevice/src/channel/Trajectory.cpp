#include "Trajectory.h"

namespace robosim {

namespace {
float clamp(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
}  // namespace

void Trajectory::reset(float pos) {
  sp_ = target_ = pos;
  sp_vel_ = sp_acc_ = target_vel_ = 0.0f;
  vel_cap_ = INFINITY;
  mode_ = TrajectoryMode::Hold;
}

void Trajectory::moveTo(float target, float vel_cap) {
  mode_ = TrajectoryMode::Position;
  target_ = target;
  vel_cap_ = vel_cap;
}

void Trajectory::runAt(float vel) {
  mode_ = TrajectoryMode::Velocity;
  target_vel_ = vel;
}

void Trajectory::hold() {
  mode_ = TrajectoryMode::Hold;
  sp_vel_ = 0.0f;
  target_ = sp_;
}

void Trajectory::decel() {
  if (mode_ != TrajectoryMode::Hold) {
    mode_ = TrajectoryMode::Decel;
  }
}

void Trajectory::shift(float delta) {
  sp_ += delta;
  target_ += delta;
}

void Trajectory::step(float dt, float vel_limit, float acc) {
  if (!(dt > 0.0f)) {
    return;
  }
  const float before = sp_vel_;
  const float d = target_ - sp_;
  if (mode_ == TrajectoryMode::Hold) {
    sp_vel_ = 0.0f;
  } else {
    float want = 0.0f;  // Decel
    if (mode_ == TrajectoryMode::Position) {
      const float vmax = vel_cap_ < vel_limit ? vel_cap_ : vel_limit;
      // The fastest speed from which a braking ramp of -acc·dt per tick still
      // stops within |d| (moving this tick included): v²/2a + v·dt/2 <= |d|.
      // The continuous sqrt(2a|d|) is a·dt/2 faster and falls behind its own
      // curve near the end, which ends a move with a jump in speed.
      const float h = 0.5f * acc * dt;
      const float v = std::sqrt(h * h + 2.0f * acc * std::fabs(d)) - h;
      want = std::copysign(v < vmax ? v : vmax, d);
    } else if (mode_ == TrajectoryMode::Velocity) {
      want = clamp(target_vel_, -vel_limit, vel_limit);
    }
    const float dv = acc * dt;
    sp_vel_ += clamp(want - sp_vel_, -dv, dv);
  }
  const float step = sp_vel_ * dt;
  if (mode_ == TrajectoryMode::Position && std::fabs(d) <= std::fabs(step) + 1e-9f &&
      d * step >= 0.0f) {
    sp_ = target_;  // arrived
    sp_vel_ = 0.0f;
  } else {
    sp_ += step;
  }
  if (mode_ == TrajectoryMode::Decel && sp_vel_ == 0.0f) {
    mode_ = TrajectoryMode::Hold;
    target_ = sp_;
  }
  sp_acc_ = (sp_vel_ - before) / dt;
}

float Trajectory::moveTime(float distance, float vel, float acc) {
  const float d = std::fabs(distance);
  if (d * acc >= vel * vel) {  // reaches full speed: trapezoid
    return d / vel + vel / acc;
  }
  return 2.0f * std::sqrt(d / acc);  // triangle
}

}  // namespace robosim
