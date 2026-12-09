#include "DCLabLocalMotor.h"

#include <math.h>

#if __has_include("esp_arduino_version.h")
#include "esp_arduino_version.h"
#endif
#ifndef ESP_ARDUINO_VERSION_MAJOR
#define ESP_ARDUINO_VERSION_MAJOR 2
#endif

namespace dclab {

namespace {

constexpr float kTwoPi = 6.28318530718f;
constexpr uint32_t kControlPeriodUs = 1000;      // 1 kHz control loop
constexpr uint32_t kFollowingErrorTimeUs = 50000;
constexpr float kMinStepRate = 4.0f;             // below this the STEP output is stopped
constexpr float kOpenLoopCorrection = 20.0f;     // (rad/s)/rad, removes step-rate rounding drift
constexpr uint8_t kPwmBits = 10;
constexpr uint32_t kPwmMax = (1u << kPwmBits) - 1;
constexpr uint32_t kServoHz = 50;                // RC servo frame: 20 ms
constexpr uint8_t kServoBits = 14;               // 1.2 us resolution (ESP32-C3 LEDC max is 14 bits)
constexpr float kServoPeriodUs = 1e6f / kServoHz;

constexpr uint8_t kFaultFollowing = 1;
constexpr uint8_t kFaultEncoder = 2;
constexpr uint8_t kFaultHardware = 4;

// Every LocalMotor gets an even LEDC channel, so it owns a timer and its own frequency
// (channels 2n and 2n+1 share a timer). DC IN/IN motors use the pair 2n, 2n+1.
int g_nextChannel = 0;

int allocateChannelPair() {
  if (g_nextChannel >= 2 * kMaxLocalMotors) {
    return -1;
  }
  int channel = g_nextChannel;
  g_nextChannel += 2;
  return channel;
}

// ---- LEDC helpers that work on ESP32 Arduino core 2.x and 3.x
bool pwmAttach(int pin, int channel, uint32_t hz, uint8_t bits = kPwmBits) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  return ledcAttachChannel(pin, hz, bits, channel);
#else
  if (ledcSetup(channel, hz, bits) == 0) {
    return false;
  }
  ledcAttachPin(pin, channel);
  return true;
#endif
}

void pwmWrite(int pin, int channel, uint32_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)channel;
  ledcWrite(pin, duty);
#else
  (void)pin;
  ledcWrite(channel, duty);
#endif
}

void toneWrite(int pin, int channel, uint32_t hz) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  (void)channel;
  ledcWriteTone(pin, hz);
#else
  (void)pin;
  ledcWriteTone(channel, hz);
#endif
}

bool readGain(JsonObjectConst gains, const char* name, float& value, String& error) {
  JsonVariantConst item = gains[name];
  if (item.isNull()) {
    return true;
  }
  float number = item.as<float>();
  if (!isfinite(number)) {
    error = String(name) + " must be a number";
    return false;
  }
  value = number;
  return true;
}

}  // namespace

const char* controlKindName(ControlKind kind) {
  switch (kind) {
    case ControlKind::ODrive:
      return "odrive";
    case ControlKind::LocalPid:
      return "pid";
    case ControlKind::OpenLoop:
      return "open";
    default:
      return "none";
  }
}

// ------------------------------------------------------------------ construction

LocalMotor LocalMotor::stepDir(int stepPin, int dirPin, int enablePin, float stepsPerRev) {
  LocalMotor motor;
  motor.kind_ = Kind::StepDir;
  motor.pins_[0] = stepPin;
  motor.pins_[1] = dirPin;
  motor.pins_[2] = enablePin;
  motor.stepsPerRev_ = stepsPerRev > 0.0f ? stepsPerRev : 200.0f;
  // Stepper defaults: follow the motion profile, correct the remaining error
  motor.pid_.kp = 20.0f;
  motor.pid_.kff = 1.0f;
  motor.pid_.omax = motor.maxStepRate_ * kTwoPi / motor.stepsPerRev_;
  return motor;
}

LocalMotor LocalMotor::dcPwmDir(int pwmPin, int dirPin, int enablePin, uint32_t pwmHz) {
  LocalMotor motor;
  motor.kind_ = Kind::DcPwmDir;
  motor.pins_[0] = pwmPin;
  motor.pins_[1] = dirPin;
  motor.pins_[2] = enablePin;
  motor.pwmHz_ = pwmHz;
  motor.pid_.kp = 0.5f;
  motor.pid_.ki = 0.5f;
  motor.pid_.kd = 0.01f;
  motor.pid_.imax = 0.5f;
  motor.pid_.omax = 1.0f;
  return motor;
}

LocalMotor LocalMotor::dcInIn(int in1Pin, int in2Pin, uint32_t pwmHz) {
  LocalMotor motor = dcPwmDir(in1Pin, in2Pin, -1, pwmHz);
  motor.kind_ = Kind::DcInIn;
  return motor;
}

LocalMotor LocalMotor::servo(int signalPin, uint16_t minUs, uint16_t maxUs, float travelRad) {
  LocalMotor motor;
  motor.kind_ = Kind::Servo;
  motor.pins_[0] = signalPin;
  motor.servoMinUs_ = minUs;
  motor.servoMaxUs_ = maxUs > minUs ? maxUs : static_cast<uint16_t>(minUs + 1000);
  motor.servoTravel_ = travelRad > 0.0f ? travelRad : 1.5707963f;
  // An RC servo moves at its own speed: default profile 3 rad/s, 30 rad/s^2 (set .motion() to change)
  motor.maxVelocity_ = 3.0f;
  motor.maxAcceleration_ = 30.0f;
  return motor;
}

LocalMotor& LocalMotor::encoder(Encoder& motorEncoder) {
  if (kind_ == Kind::Servo) {
    return *this;   // the servo closes its own loop
  }
  encoder_ = motorEncoder.type() == EncoderType::None ? nullptr : &motorEncoder;
  return *this;
}

LocalMotor& LocalMotor::pid(float kp, float ki, float kd) {
  pid_.kp = kp;
  pid_.ki = ki;
  pid_.kd = kd;
  return *this;
}

LocalMotor& LocalMotor::feedForward(float kff) {
  pid_.kff = kff;
  return *this;
}

LocalMotor& LocalMotor::integralLimit(float imax) {
  pid_.imax = fabsf(imax);
  return *this;
}

LocalMotor& LocalMotor::outputLimit(float omax) {
  pid_.omax = fabsf(omax);
  return *this;
}

LocalMotor& LocalMotor::motion(float maxVelocity, float maxAcceleration) {
  setMotionLimits(maxVelocity, maxAcceleration, 0.0f);
  return *this;
}

LocalMotor& LocalMotor::followingError(float motorRad) {
  followingError_ = fabsf(motorRad);
  return *this;
}

LocalMotor& LocalMotor::reversed(bool on) {
  reversed_ = on;
  return *this;
}

LocalMotor& LocalMotor::enableActiveHigh(bool on) {
  enableActiveHigh_ = on;
  return *this;
}

LocalMotor& LocalMotor::maxStepRate(float stepsPerSecond) {
  if (stepsPerSecond > 0.0f) {
    maxStepRate_ = stepsPerSecond;
    pid_.omax = fminf(pid_.omax, maxStepRate_ * kTwoPi / stepsPerRev_);
  }
  return *this;
}

const char* LocalMotor::kindName() const {
  switch (kind_) {
    case Kind::StepDir:
      return "stepdir";
    case Kind::DcPwmDir:
      return "pwm_dir";
    case Kind::Servo:
      return "servo";
    default:
      return "in_in";
  }
}

ControlKind LocalMotor::controlKind() const {
  if (kind_ == Kind::Servo) {
    return ControlKind::OpenLoop;   // no feedback: position = last commanded angle
  }
  if (kind_ == Kind::StepDir && encoder_ == nullptr && !isfinite(external_)) {
    return ControlKind::OpenLoop;
  }
  return ControlKind::LocalPid;
}

// ------------------------------------------------------------------ lifecycle

bool LocalMotor::begin() {
  if (started_) {
    return error_[0] == '\0';
  }
  started_ = true;
  channel_ = allocateChannelPair();
  if (channel_ < 0) {
    error_ = "too many local motors (max 4 per board)";
    latchFault(kFaultHardware, error_);
    return false;
  }

  bool ok = true;
  if (kind_ == Kind::StepDir) {
    pinMode(pins_[1], OUTPUT);
    if (pins_[2] >= 0) {
      pinMode(pins_[2], OUTPUT);
    }
    writeEnablePin(false);
    ok = pwmAttach(pins_[0], channel_, 1000);
    toneWrite(pins_[0], channel_, 0);
  } else if (kind_ == Kind::DcPwmDir) {
    pinMode(pins_[1], OUTPUT);
    if (pins_[2] >= 0) {
      pinMode(pins_[2], OUTPUT);
      digitalWrite(pins_[2], LOW);
    }
    ok = pwmAttach(pins_[0], channel_, pwmHz_);
    pwmWrite(pins_[0], channel_, 0);
  } else if (kind_ == Kind::Servo) {
    ok = pwmAttach(pins_[0], channel_, kServoHz, kServoBits);
    pwmWrite(pins_[0], channel_, 0);   // no pulses until enabled: the servo stays limp
  } else {
    ok = pwmAttach(pins_[0], channel_, pwmHz_) && pwmAttach(pins_[1], channel_ + 1, pwmHz_);
    pwmWrite(pins_[0], channel_, 0);
    pwmWrite(pins_[1], channel_ + 1, 0);
  }
  if (!ok) {
    error_ = "could not start the PWM/step output (LEDC)";
    latchFault(kFaultHardware, error_);
    return false;
  }

  if (encoder_ != nullptr && !encoder_->begin()) {
    error_ = encoder_->lastError();
    // not latched yet: the joint is still readable; enabling checks encoder health
  } else {
    error_ = "";
  }
  lastServiceUs_ = micros();
  holdHere();
  return true;
}

void LocalMotor::enable() {
  if (!started_ && !begin()) {
    return;
  }
  if (faultBits_ != 0) {
    return;   // clear the fault first
  }
  if (encoder_ != nullptr && !encoder_->healthy()) {
    latchFault(kFaultEncoder, encoder_->lastError());
    return;
  }
  testState_ = TestState::Idle;
  holdHere();
  enabled_ = true;
  if (kind_ == Kind::Servo) {
    writeServo(setpoint_);   // last commanded angle (0 = centre after power-up: an RC servo has no feedback)
    return;
  }
  writeEnablePin(true);
  if (kind_ == Kind::DcPwmDir && pins_[2] >= 0) {
    digitalWrite(pins_[2], HIGH);
  }
}

void LocalMotor::disable() {
  enabled_ = false;
  if (testState_ == TestState::Running) {
    testState_ = TestState::Idle;   // STOP / watchdog abort a direction test
  }
  if (!started_) {
    return;
  }
  outputsOff();
  output_ = 0.0f;
}

void LocalMotor::outputsOff() {
  if (kind_ == Kind::Servo) {
    pwmWrite(pins_[0], channel_, 0);
    return;
  }
  if (kind_ == Kind::StepDir) {
    setStepRate(0.0f);
    writeEnablePin(false);
  } else {
    setDuty(0.0f);
    if (kind_ == Kind::DcPwmDir && pins_[2] >= 0) {
      digitalWrite(pins_[2], LOW);
    }
  }
}

void LocalMotor::clearErrors() {
  if (faultBits_ & kFaultHardware) {
    return;   // pin/LEDC problems need a configuration change
  }
  faultBits_ = 0;
  faultText_ = "";
  followingSinceUs_ = 0;
}

void LocalMotor::latchFault(uint8_t bit, const char* text) {
  faultBits_ |= bit;
  faultText_ = text;
  disable();
}

const char* LocalMotor::faultCode() const {
  if (faultBits_ & kFaultHardware) {
    return "CONFIG";
  }
  if (faultBits_ & kFaultEncoder) {
    return "ENCODER";
  }
  if (faultBits_ & kFaultFollowing) {
    return "FOLLOWING_ERROR";
  }
  return nullptr;
}

bool LocalMotor::online() const {
  if (!started_ || (faultBits_ & kFaultHardware)) {
    return false;
  }
  return encoder_ == nullptr || encoder_->healthy();
}

// ------------------------------------------------------------------ commands

void LocalMotor::setPosition(float motorRad) {
  if (!isfinite(motorRad)) {
    return;
  }
  if (mode_ != Mode::Position) {
    goal_ = setpoint_;
  }
  mode_ = Mode::Position;
  goal_ = motorRad;
}

void LocalMotor::setPositionStep(float motorRad) {
  if (!isfinite(motorRad)) {
    return;
  }
  mode_ = Mode::Position;
  goal_ = motorRad;
  setpoint_ = motorRad;          // skip the profile: the PID sees the whole step at once
  setpointVelocity_ = 0.0f;
}

void LocalMotor::setVelocity(float motorRadPerSec) {
  if (!isfinite(motorRadPerSec)) {
    return;
  }
  mode_ = Mode::Velocity;
  goalVelocity_ = constrain(motorRadPerSec, -maxVelocity_, maxVelocity_);
}

void LocalMotor::holdHere() {
  float here = measured();
  setpoint_ = here;
  goal_ = here;
  goalVelocity_ = 0.0f;
  setpointVelocity_ = 0.0f;
  mode_ = Mode::Position;
  pid_.reset(here);
  followingSinceUs_ = 0;
}

void LocalMotor::setMotionLimits(float maxVelocity, float maxAcceleration, float followingError) {
  if (maxVelocity > 0.0f && isfinite(maxVelocity)) {
    maxVelocity_ = maxVelocity;
  }
  if (maxAcceleration > 0.0f && isfinite(maxAcceleration)) {
    maxAcceleration_ = maxAcceleration;
  }
  if (followingError > 0.0f && isfinite(followingError)) {
    followingError_ = followingError;
  }
}

bool LocalMotor::setGains(JsonObjectConst gains, String& error) {
  if (kind_ == Kind::Servo) {
    error = "RC servo: the position loop is inside the servo";
    return false;
  }
  if (controlKind() == ControlKind::OpenLoop) {
    error = "open-loop stepper: add a motor encoder to use PID";
    return false;
  }
  Pid next = pid_;
  if (!readGain(gains, "kp", next.kp, error) || !readGain(gains, "ki", next.ki, error) ||
      !readGain(gains, "kd", next.kd, error) || !readGain(gains, "kff", next.kff, error) ||
      !readGain(gains, "imax", next.imax, error) || !readGain(gains, "omax", next.omax, error)) {
    return false;
  }
  if (next.kp < 0 || next.ki < 0 || next.kd < 0 || next.imax < 0 || next.omax <= 0) {
    error = "gains and limits must be >= 0 (omax > 0)";
    return false;
  }
  if (kind_ != Kind::StepDir && next.omax > 1.0f) {
    error = "DC motor: omax is a duty, at most 1.0";
    return false;
  }
  if (kind_ == Kind::StepDir) {
    next.omax = fminf(next.omax, maxStepRate_ * kTwoPi / stepsPerRev_);
  }
  pid_.kp = next.kp;
  pid_.ki = next.ki;
  pid_.kd = next.kd;
  pid_.kff = next.kff;
  pid_.imax = next.imax;
  pid_.omax = next.omax;
  gainsSet_ = true;
  return true;
}

void LocalMotor::writeGains(JsonObject out) const {
  out["kp"] = pid_.kp;
  out["ki"] = pid_.ki;
  out["kd"] = pid_.kd;
  out["kff"] = pid_.kff;
  out["imax"] = pid_.imax;
  out["omax"] = pid_.omax;
}

// ------------------------------------------------------------------ feedback

float LocalMotor::position() const {
  if (kind_ == Kind::Servo) {
    return setpoint_;   // no feedback from an RC servo: report the commanded angle
  }
  if (encoder_ != nullptr) {
    return encoder_->read();
  }
  return stepCount_ * kTwoPi / stepsPerRev_;
}

float LocalMotor::velocity() const {
  if (kind_ == Kind::Servo) {
    return setpointVelocity_;
  }
  if (encoder_ != nullptr) {
    return encoder_->velocity();
  }
  return appliedRate_ * kTwoPi / stepsPerRev_;
}

float LocalMotor::measured() const {
  return isfinite(external_) ? external_ : position();
}

// ------------------------------------------------------------------ control loop

void LocalMotor::service(uint32_t nowUs) {
  if (!started_) {
    return;
  }
  if (encoder_ != nullptr) {
    encoder_->update();
  }
  uint32_t elapsed = nowUs - lastServiceUs_;
  if (elapsed < kControlPeriodUs) {
    return;
  }
  lastServiceUs_ = nowUs;
  float dt = fminf(static_cast<float>(elapsed) * 1e-6f, 0.02f);

  if (kind_ == Kind::Servo) {
    if (!enabled_) {
      output_ = 0.0f;
      return;   // pulses stay off; the setpoint keeps the last commanded angle
    }
    advanceSetpoint(dt);
    setpoint_ = constrain(setpoint_, -0.5f * servoTravel_, 0.5f * servoTravel_);
    goal_ = constrain(goal_, -0.5f * servoTravel_, 0.5f * servoTravel_);
    writeServo(setpoint_);
    output_ = setpoint_;
    return;
  }

  // Open-loop step counting uses the rate that was really on the pin
  stepCount_ += appliedRate_ * dt;

  if (testState_ == TestState::Running) {
    serviceDirectionTest(nowUs);
    return;
  }
  if (!enabled_) {
    holdHere();
    output_ = 0.0f;
    return;
  }
  if (encoder_ != nullptr && !encoder_->healthy()) {
    latchFault(kFaultEncoder, encoder_->lastError());
    return;
  }

  advanceSetpoint(dt);
  float now = measured();
  float out;
  if (controlKind() == ControlKind::OpenLoop) {
    out = setpointVelocity_ + kOpenLoopCorrection * (setpoint_ - now);
  } else {
    out = pid_.update(setpoint_, now, setpointVelocity_, dt);
    if (followingError_ > 0.0f && fabsf(setpoint_ - now) > followingError_) {
      if (followingSinceUs_ == 0) {
        followingSinceUs_ = nowUs | 1;
      } else if (nowUs - followingSinceUs_ > kFollowingErrorTimeUs) {
        latchFault(kFaultFollowing, "position error too large (stalled, blocked or wrong direction)");
        return;
      }
    } else {
      followingSinceUs_ = 0;
    }
  }
  applyOutput(out, dt);
}

void LocalMotor::advanceSetpoint(float dt) {
  float accel = maxAcceleration_;
  if (mode_ == Mode::Velocity) {
    float change = constrain(goalVelocity_ - setpointVelocity_, -accel * dt, accel * dt);
    setpointVelocity_ += change;
    setpoint_ += setpointVelocity_ * dt;
    goal_ = setpoint_;
    return;
  }
  float remaining = goal_ - setpoint_;
  if (fabsf(remaining) < 1e-6f && fabsf(setpointVelocity_) < 1e-4f) {
    setpoint_ = goal_;
    setpointVelocity_ = 0.0f;
    return;
  }
  // Trapezoidal profile: the fastest speed that can still stop at the goal
  float desired = copysignf(fminf(maxVelocity_, sqrtf(2.0f * accel * fabsf(remaining))), remaining);
  float change = constrain(desired - setpointVelocity_, -accel * dt, accel * dt);
  setpointVelocity_ += change;
  float step = setpointVelocity_ * dt;
  if ((remaining > 0.0f && step >= remaining) || (remaining < 0.0f && step <= remaining)) {
    setpoint_ = goal_;
    setpointVelocity_ = 0.0f;
  } else {
    setpoint_ += step;
  }
}

void LocalMotor::applyOutput(float out, float dt) {
  (void)dt;
  if (kind_ == Kind::StepDir) {
    float limit = maxStepRate_ * kTwoPi / stepsPerRev_;
    out = constrain(out, -limit, limit);
    output_ = out;
    setStepRate(out * stepsPerRev_ / kTwoPi);
  } else {
    out = constrain(out, -1.0f, 1.0f);
    output_ = out;
    setDuty(out);
  }
}

void LocalMotor::setStepRate(float stepsPerSecond) {
  if (fabsf(stepsPerSecond) < kMinStepRate) {
    stepsPerSecond = 0.0f;
  }
  bool forward = stepsPerSecond >= 0.0f;
  float magnitude = fabsf(stepsPerSecond);
  float previous = fabsf(appliedRate_);
  bool directionChanged = (appliedRate_ < 0.0f) != (stepsPerSecond < 0.0f);
  // Retune the LEDC timer only for real changes: it takes a few microseconds
  if (magnitude == 0.0f || previous == 0.0f || directionChanged || fabsf(magnitude - previous) > 0.005f * previous + 0.5f) {
    digitalWrite(pins_[1], (forward != reversed_) ? HIGH : LOW);
    toneWrite(pins_[0], channel_, static_cast<uint32_t>(magnitude + 0.5f));
    appliedRate_ = magnitude == 0.0f ? 0.0f : (forward ? magnitude : -magnitude);
  }
}

void LocalMotor::setDuty(float duty) {
  if (reversed_) {
    duty = -duty;
  }
  uint32_t level = static_cast<uint32_t>(fminf(fabsf(duty), 1.0f) * kPwmMax + 0.5f);
  if (kind_ == Kind::DcPwmDir) {
    digitalWrite(pins_[1], duty >= 0.0f ? HIGH : LOW);
    pwmWrite(pins_[0], channel_, level);
  } else {
    pwmWrite(pins_[0], channel_, duty >= 0.0f ? level : 0);
    pwmWrite(pins_[1], channel_ + 1, duty >= 0.0f ? 0 : level);
  }
}

void LocalMotor::writeServo(float motorRad) {
  float half = 0.5f * servoTravel_;
  float position = constrain(reversed_ ? -motorRad : motorRad, -half, half);
  float us = servoMinUs_ + (position + half) / servoTravel_ * (servoMaxUs_ - servoMinUs_);
  uint32_t full = (1u << kServoBits) - 1;
  pwmWrite(pins_[0], channel_, static_cast<uint32_t>(us / kServoPeriodUs * full + 0.5f));
}

void LocalMotor::writeEnablePin(bool on) {
  if (kind_ == Kind::StepDir && pins_[2] >= 0) {
    digitalWrite(pins_[2], (on == enableActiveHigh_) ? HIGH : LOW);
  }
}

// ------------------------------------------------------------------ calibration

namespace {
constexpr float kTestStepperSpeed = 2.0f;     // motor rad/s during the stepper direction test
constexpr uint32_t kTestDcTimeUs = 600000;    // DC test: at most 0.6 s
}  // namespace

bool LocalMotor::startDirectionTest(float travel, float duty, String& error) {
  if (!started_ || (faultBits_ & kFaultHardware)) {
    error = "motor not started (check its configuration)";
    return false;
  }
  if (enabled_) {
    error = "disable the joint first: the test moves the motor open loop";
    return false;
  }
  if (testState_ == TestState::Running) {
    error = "a direction test is already running";
    return false;
  }
  if (kind_ == Kind::Servo) {
    error = "an RC servo has no feedback to test: check its direction by eye (reverse it if needed)";
    return false;
  }
  if (!isfinite(travel) || travel == 0.0f) {
    travel = 0.5f;
  }
  travel = constrain(fabsf(travel), 0.05f, kind_ == Kind::StepDir ? 3.0f : 6.3f);
  if (!isfinite(duty) || duty == 0.0f) {
    duty = 0.3f;
  }
  testStart_ = measured();          // motor encoder, or the joint encoder when the PID follows it
  testEncoderStart_ = encoder_ != nullptr ? encoder_->read() : NAN;
  testTravel_ = travel;
  testResult_ = NAN;
  testStartUs_ = micros();
  writeEnablePin(true);
  if (kind_ == Kind::StepDir) {
    float speed = fminf(kTestStepperSpeed, maxStepRate_ * kTwoPi / stepsPerRev_);
    testCommand_ = travel;
    testDurationUs_ = static_cast<uint32_t>(travel / speed * 1e6f);
    setStepRate(speed * stepsPerRev_ / kTwoPi);
    output_ = speed;
  } else {
    duty = constrain(fabsf(duty), 0.05f, 0.8f);
    testCommand_ = duty;
    testDurationUs_ = kTestDcTimeUs;
    if (kind_ == Kind::DcPwmDir && pins_[2] >= 0) {
      digitalWrite(pins_[2], HIGH);
    }
    setDuty(duty);
    output_ = duty;
  }
  testState_ = TestState::Running;
  return true;
}

void LocalMotor::serviceDirectionTest(uint32_t nowUs) {
  bool done = nowUs - testStartUs_ >= testDurationUs_;
  if (kind_ != Kind::StepDir && fabsf(measured() - testStart_) >= testTravel_) {
    done = true;
  }
  if (done) {
    finishDirectionTest();
  }
}

void LocalMotor::finishDirectionTest() {
  outputsOff();
  output_ = 0.0f;
  testResult_ = encoder_ != nullptr ? encoder_->read() - testEncoderStart_ : NAN;
  testState_ = TestState::Done;
  holdHere();
}

bool LocalMotor::takeDirectionTestResult(float& encoderDelta, float& commanded) {
  if (testState_ != TestState::Done) {
    return false;
  }
  encoderDelta = testResult_;
  commanded = testCommand_;
  testState_ = TestState::Idle;
  return true;
}

}  // namespace dclab
