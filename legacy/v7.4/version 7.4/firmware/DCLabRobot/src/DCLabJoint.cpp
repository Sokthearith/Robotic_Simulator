#include "DCLabJoint.h"

#include <math.h>

namespace dclab {

namespace {
constexpr float kRadPerDeg = 0.0174532925199f;
}

void Joint::setup(const char* name, Actuator* motor, Encoder* encoder) {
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

Joint& Joint::maxAcceleration(float radPerSec2) {
  maxAcceleration_ = fabsf(radPerSec2);
  return *this;
}

Joint& Joint::followingError(float rad) {
  followingError_ = fabsf(rad);
  return *this;
}

Joint& Joint::feedback(Feedback source) {
  feedback_ = source;
  return *this;
}

Joint& Joint::home(float rad) {
  home_ = rad;
  return *this;
}

Joint& Joint::homeDegrees(float deg) {
  return home(deg * kRadPerDeg);
}

// ------------------------------------------------------------------ feedback

float Joint::motorSidePosition() const {
  if (motor_ != nullptr && motor_->hasFeedback()) {
    return motor_->position() / (gear_ * direction_) - offset_;
  }
  return NAN;
}

float Joint::jointEncoderPosition() const {
  return hasExternalEncoder() ? encoder_->read() : NAN;
}

float Joint::position() const {
  if (hasExternalEncoder()) {
    return encoder_->read();
  }
  return motorSidePosition();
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

float Joint::target() const {
  if (motor_ == nullptr) {
    return NAN;
  }
  float motorTarget = motor_->target();
  return isfinite(motorTarget) ? motorTarget / (gear_ * direction_) - offset_ : NAN;
}

float Joint::controlOutput() const {
  return motor_ != nullptr ? motor_->output() : NAN;
}

// ------------------------------------------------------------------ commands

bool Joint::enable() {
  if (motor_ == nullptr) {
    return false;
  }
  if (!motor_->enabled() && hasAbsoluteJointEncoder()) {
    alignToJointEncoder();   // removes drift / missed steps collected while it was off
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

bool Joint::setPositionStep(float rad) {
  if (motor_ == nullptr || !isfinite(rad)) {
    return false;
  }
  if (min_ < max_) {
    rad = constrain(rad, min_, max_);
  }
  motor_->setPositionStep((rad + offset_) * gear_ * direction_);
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

void Joint::zeroHere(float atRad) {
  if (!isfinite(atRad)) {
    atRad = 0.0f;
  }
  startupSynced_ = true;
  if (motor_ != nullptr && motor_->hasFeedback()) {
    offset_ = motor_->position() / (gear_ * direction_) - atRad;
  }
  if (hasExternalEncoder()) {
    encoder_->setZero(atRad);
  }
  if (motor_ != nullptr) {
    service(micros());     // refresh the joint-encoder feedback with the new zero
    motor_->holdHere();    // no jump: the current position is the new setpoint
  }
}

void Joint::alignToJointEncoder() {
  if (motor_ == nullptr || !motor_->hasFeedback() || !hasExternalEncoder() || !encoder_->hasReading()) {
    return;
  }
  offset_ = motor_->position() / (gear_ * direction_) - encoder_->read();
}

// Once, when the motor and the encoders have their first reading after power-up
void Joint::syncAtStartup() {
  if (motor_ == nullptr) {
    startupSynced_ = true;
    return;
  }
  if (!motor_->hasFeedback() || (hasExternalEncoder() && !encoder_->hasReading())) {
    return;   // try again on the next update
  }
  startupSynced_ = true;
  if (hasAbsoluteJointEncoder()) {
    alignToJointEncoder();
  } else if (isfinite(home_)) {
    zeroHere(home_);
  }
}

void Joint::service(uint32_t nowUs) {
  if (motor_ == nullptr) {
    return;
  }
  if (!startupSynced_) {
    syncAtStartup();
  }
  if (feedback_ == Feedback::Joint && hasExternalEncoder() && motor_->acceptsExternalFeedback()) {
    motor_->setExternalFeedback((encoder_->read() + offset_) * gear_ * direction_);
  } else if (motor_->acceptsExternalFeedback()) {
    motor_->setExternalFeedback(NAN);
  }
  motor_->service(nowUs);
}

void Joint::applyMotionLimits() {
  if (motor_ == nullptr) {
    return;
  }
  float scale = fabsf(gear_);
  motor_->setMotionLimits(maxVelocity_ * scale, maxAcceleration_ * scale, followingError_ * scale);
}

// ------------------------------------------------------------------ status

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
  if (motor_ != nullptr && (motor_->axisError() != 0 || motor_->faultCode() != nullptr)) {
    return true;
  }
  return hasExternalEncoder() && !encoder_->healthy();
}

const char* Joint::faultText() const {
  if (motor_ != nullptr && motor_->faultCode() != nullptr) {
    return motor_->faultText();
  }
  if (odrive() != nullptr && odrive()->axisError() != 0) {
    return "ODrive axis error (run dump_errors(odrv0) in odrivetool)";
  }
  if (hasExternalEncoder() && !encoder_->healthy()) {
    return encoder_->lastError();
  }
  return "";
}

}  // namespace dclab
