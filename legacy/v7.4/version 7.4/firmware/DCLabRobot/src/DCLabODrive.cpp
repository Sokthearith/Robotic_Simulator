#include "DCLabODrive.h"

namespace dclab {

namespace {

constexpr float kTwoPi = 6.28318530718f;
constexpr uint32_t kOnlineTimeoutMs = 500;

// CANSimple command ids (ODrive 0.5.x)
constexpr uint8_t kHeartbeat = 0x01;
constexpr uint8_t kSetAxisState = 0x07;
constexpr uint8_t kGetEncoderEstimates = 0x09;
constexpr uint8_t kSetControllerMode = 0x0B;
constexpr uint8_t kSetInputPos = 0x0C;
constexpr uint8_t kSetInputVel = 0x0D;
constexpr uint8_t kSetTrajVelLimit = 0x11;
constexpr uint8_t kSetTrajAccelLimits = 0x12;
constexpr uint8_t kGetVbusVoltage = 0x17;
constexpr uint8_t kClearErrors = 0x18;
constexpr uint8_t kSetPosGain = 0x1A;
constexpr uint8_t kSetVelGains = 0x1B;

constexpr uint32_t kControlVelocity = 2;
constexpr uint32_t kControlPosition = 3;
constexpr uint32_t kInputPassthrough = 1;
constexpr uint32_t kInputVelRamp = 2;
constexpr uint32_t kInputTrapTraj = 5;

}  // namespace

ODriveMotor::ODriveMotor(CanBus& bus, uint8_t nodeId) : bus_(bus), nodeId_(nodeId & 0x3F) {}

bool ODriveMotor::begin() {
  if (!started_) {
    started_ = true;
    bus_.addListener(this);
  }
  return bus_.begin();
}

void ODriveMotor::send(uint8_t command, const void* data, uint8_t length, bool remote) {
  bus_.send((static_cast<uint32_t>(nodeId_) << 5) | command, data, length, remote);
}

bool ODriveMotor::online() const {
  return lastHeartbeatMs_ != 0 && millis() - lastHeartbeatMs_ < kOnlineTimeoutMs;
}

float ODriveMotor::position() const {
  return positionTurns_ * kTwoPi;
}

float ODriveMotor::velocity() const {
  return velocityTurns_ * kTwoPi;
}

void ODriveMotor::setControllerMode(uint32_t controlMode, uint32_t inputMode) {
  uint32_t payload[2] = {controlMode, inputMode};
  send(kSetControllerMode, payload, 8);
  controlMode_ = controlMode;
  inputMode_ = inputMode;
}

void ODriveMotor::sendInputPosition(float turns) {
  uint8_t payload[8] = {};  // pos (float), vel_ff (int16), torque_ff (int16)
  memcpy(payload, &turns, 4);
  send(kSetInputPos, payload, 8);
  targetTurns_ = turns;
}

void ODriveMotor::sendInputVelocity(float turnsPerSec) {
  uint8_t payload[8] = {};  // vel (float), torque_ff (float)
  memcpy(payload, &turnsPerSec, 4);
  send(kSetInputVel, payload, 8);
}

void ODriveMotor::enable() {
  begin();
  // The ODrive may have rebooted since the limits/gains were sent: send them again
  if (trajVelocity_ > 0.0f || trajAcceleration_ > 0.0f) {
    setMotionLimits(trajVelocity_, trajAcceleration_, 0.0f);
  }
  if (isfinite(posGain_)) {
    send(kSetPosGain, &posGain_, 4);
  }
  if (isfinite(velGain_) && isfinite(velIntGain_)) {
    float payload[2] = {velGain_, velIntGain_};
    send(kSetVelGains, payload, 8);
  }
  // Enter closed loop holding velocity 0 so the motor cannot jump to an old target.
  sendInputVelocity(0.0f);
  setControllerMode(kControlVelocity, kInputVelRamp);
  uint32_t requested = ClosedLoop;
  send(kSetAxisState, &requested, 4);
}

void ODriveMotor::disable() {
  begin();
  uint32_t requested = Idle;
  send(kSetAxisState, &requested, 4);
}

void ODriveMotor::setPosition(float motorRad) {
  begin();
  if (controlMode_ != kControlPosition || inputMode_ != kInputTrapTraj) {
    // Start the trajectory from where the motor is now
    if (controlMode_ != kControlPosition) {
      sendInputPosition(positionTurns_);
    }
    setControllerMode(kControlPosition, kInputTrapTraj);
  }
  sendInputPosition(motorRad / kTwoPi);
}

void ODriveMotor::setPositionStep(float motorRad) {
  begin();
  if (controlMode_ != kControlPosition || inputMode_ != kInputPassthrough) {
    if (controlMode_ != kControlPosition) {
      sendInputPosition(positionTurns_);
    }
    setControllerMode(kControlPosition, kInputPassthrough);
  }
  sendInputPosition(motorRad / kTwoPi);
}

void ODriveMotor::setVelocity(float motorRadPerSec) {
  begin();
  if (controlMode_ != kControlVelocity) {
    setControllerMode(kControlVelocity, kInputVelRamp);
  }
  sendInputVelocity(motorRadPerSec / kTwoPi);
}

void ODriveMotor::clearErrors() {
  begin();
  send(kClearErrors, nullptr, 0);
}

bool ODriveMotor::setGains(JsonObjectConst gains, String& error) {
  float pos = posGain_;
  float vel = velGain_;
  float velInt = velIntGain_;
  JsonVariantConst item = gains["pos_gain"];
  if (!item.isNull()) {
    pos = item.as<float>();
  }
  item = gains["vel_gain"];
  if (!item.isNull()) {
    vel = item.as<float>();
  }
  item = gains["vel_int_gain"];
  if (!item.isNull()) {
    velInt = item.as<float>();
  }
  bool velocityGiven = !gains["vel_gain"].isNull() || !gains["vel_int_gain"].isNull();
  if ((!gains["pos_gain"].isNull() && !(isfinite(pos) && pos >= 0.0f)) ||
      (velocityGiven && !(isfinite(vel) && vel >= 0.0f && isfinite(velInt) && velInt >= 0.0f))) {
    error = velocityGiven && (!isfinite(vel) || !isfinite(velInt))
                ? "ODrive sets vel_gain and vel_int_gain together: give both"
                : "gains must be numbers >= 0";
    return false;
  }
  begin();
  if (!gains["pos_gain"].isNull()) {
    send(kSetPosGain, &pos, 4);
    posGain_ = pos;
  }
  if (velocityGiven) {
    float payload[2] = {vel, velInt};
    send(kSetVelGains, payload, 8);
    velGain_ = vel;
    velIntGain_ = velInt;
  }
  return true;
}

void ODriveMotor::writeGains(JsonObject out) const {
  // NAN = not set from the studio yet (the ODrive keeps its own saved values)
  if (isfinite(posGain_)) out["pos_gain"] = posGain_; else out["pos_gain"] = nullptr;
  if (isfinite(velGain_)) out["vel_gain"] = velGain_; else out["vel_gain"] = nullptr;
  if (isfinite(velIntGain_)) out["vel_int_gain"] = velIntGain_; else out["vel_int_gain"] = nullptr;
}

void ODriveMotor::setMotionLimits(float maxVelocity, float maxAcceleration, float followingError) {
  (void)followingError;   // the ODrive has its own checks
  begin();
  if (maxVelocity > 0.0f && isfinite(maxVelocity)) {
    trajVelocity_ = maxVelocity;
    float turnsPerSec = maxVelocity / kTwoPi;
    send(kSetTrajVelLimit, &turnsPerSec, 4);
  }
  if (maxAcceleration > 0.0f && isfinite(maxAcceleration)) {
    trajAcceleration_ = maxAcceleration;
    float accel[2] = {maxAcceleration / kTwoPi, maxAcceleration / kTwoPi};   // accel, decel in turn/s^2
    send(kSetTrajAccelLimits, accel, 8);
  }
}

void ODriveMotor::requestFeedback() {
  send(kGetEncoderEstimates, nullptr, 8, true);
}

void ODriveMotor::requestBusVoltage() {
  send(kGetVbusVoltage, nullptr, 8, true);
}

void ODriveMotor::onCanFrame(uint32_t id, const uint8_t* data, uint8_t length, bool remote) {
  if (remote || ((id >> 5) & 0x3F) != nodeId_) {
    return;
  }
  switch (id & 0x1F) {
    case kHeartbeat: {
      if (length < 5) {
        return;
      }
      if (!online()) {
        controlMode_ = 0;  // the ODrive (re)appeared: resend the mode before the next command
      }
      uint32_t error;
      memcpy(&error, data, 4);
      axisError_ = error;
      state_ = data[4];
      lastHeartbeatMs_ = millis();
      if (lastHeartbeatMs_ == 0) {
        lastHeartbeatMs_ = 1;
      }
      break;
    }
    case kGetEncoderEstimates: {
      if (length < 8) {
        return;
      }
      float position;
      float velocity;
      memcpy(&position, data, 4);
      memcpy(&velocity, data + 4, 4);
      positionTurns_ = position;
      velocityTurns_ = velocity;
      lastFeedbackMs_ = millis();
      if (lastFeedbackMs_ == 0) {
        lastFeedbackMs_ = 1;
      }
      break;
    }
    case kGetVbusVoltage: {
      if (length < 4) {
        return;
      }
      float voltage;
      memcpy(&voltage, data, 4);
      vbus_ = voltage;
      break;
    }
    default:
      break;
  }
}

}  // namespace dclab
