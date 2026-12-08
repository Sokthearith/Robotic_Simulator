#include "DCLabJoint.h"

#include <math.h>

namespace dclab {

namespace {
constexpr float kRadPerDeg = 0.0174532925199f;
}

void Joint::setup(const char* name, ODriveMotor* motor, Encoder* encoder) {
  strncpy(name_, name ? name : "", sizeof(name_) - 1);
  name_[sizeof(name_) - 1] = '\0';
  motor_ = motor;
  encoder_ = encoder;
}

Joint& Joint::gearRatio(float motorTurnsPerJointTurn) {
  if (motorTurnsPerJointTurn != 0.0f && isfinite(motorTurnsPerJointTurn)) {
    gear_ = fabsf(motorTurnsPerJointTurn);
  }
  return *this;
}

Joint& Joint::reversed(bool on) {
  direction_ = on ? -1.0f : 1.0f;
  return *this;
}

Joint& Joint::offset(float rad) {
  offset_ = rad;
  return *this;
}

Joint& Joint::limits(float minRad, float maxRad) {
  min_ = minRad;
  max_ = maxRad;
  return *this;
}

Joint& Joint::limitsDegrees(float minDeg, float maxDeg) {
  return limits(minDeg * kRadPerDeg, maxDeg * kRadPerDeg);
}

Joint& Joint::maxVelocity(float radPerSec) {
  maxVelocity_ = fabsf(radPerSec);
  return *this;
}

float Joint::position() const {
  if (hasExternalEncoder()) {
    return encoder_->read();
  }
  if (motor_ != nullptr && motor_->hasFeedback()) {
    return motor_->position() / (gear_ * direction_) - offset_;
  }
  return NAN;
}

float Joint::positionDegrees() const {
  return position() / kRadPerDeg;
}

float Joint::velocity() const {
  if (hasExternalEncoder()) {
    return encoder_->velocity();
  }
  if (motor_ != nullptr && motor_->hasFeedback()) {
    return motor_->velocity() / (gear_ * direction_);
  }
  return NAN;
}

bool Joint::enable() {
  if (motor_ == nullptr) {
    return false;
  }
  motor_->enable();
  return true;
}

void Joint::disable() {
  if (motor_ != nullptr) {
    motor_->disable();
  }
}

bool Joint::setPosition(float rad) {
  if (motor_ == nullptr || !isfinite(rad)) {
    return false;
  }
  if (min_ < max_) {
    rad = constrain(rad, min_, max_);
  }
  motor_->setPosition((rad + offset_) * gear_ * direction_);
  return true;
}

bool Joint::setPositionDegrees(float deg) {
  return setPosition(deg * kRadPerDeg);
}

bool Joint::setVelocity(float radPerSec) {
  if (motor_ == nullptr || !isfinite(radPerSec)) {
    return false;
  }
  if (maxVelocity_ > 0.0f) {
    radPerSec = constrain(radPerSec, -maxVelocity_, maxVelocity_);
  }
  motor_->setVelocity(radPerSec * gear_ * direction_);
  return true;
}

void Joint::clearErrors() {
  if (motor_ != nullptr) {
    motor_->clearErrors();
  }
}

void Joint::zeroHere() {
  if (motor_ != nullptr && motor_->hasFeedback()) {
    offset_ = motor_->position() / (gear_ * direction_);
  }
  if (hasExternalEncoder()) {
    encoder_->setZero(0.0f);
  }
}

bool Joint::online() const {
  if (motor_ != nullptr) {
    return motor_->online();
  }
  return hasExternalEncoder() && encoder_->healthy();
}

bool Joint::enabled() const {
  return motor_ != nullptr && motor_->enabled();
}

bool Joint::faulted() const {
  if (motor_ != nullptr && motor_->axisError() != 0) {
    return true;
  }
  return hasExternalEncoder() && !encoder_->healthy();
}

const char* Joint::faultText() const {
  if (motor_ != nullptr && motor_->axisError() != 0) {
    return "ODrive axis error (run dump_errors(odrv0) in odrivetool)";
  }
  if (hasExternalEncoder() && !encoder_->healthy()) {
    return encoder_->lastError();
  }
  return "";
}

}  // namespace dclab
