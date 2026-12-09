// One ODrive axis on CAN (CANSimple protocol, ODrive firmware 0.5.x as used by
// the MKS ODrive Mini). Every axis has its own node id (0-63):
// MKS ODrive Mini = one motor per board (axis0): board A = 0, board B = 1, ...
// Set once with odrivetool (fw 0.5.1):  odrv0.axis0.config.can_node_id = 1
// and park the unused axis1 on a free id per board (e.g. 62, 63).
//
// The ODrive runs its own cascaded loop. From the studio you can tune it (pos_gain,
// vel_gain, vel_int_gain) and set the trajectory limits; both are kept in the ODrive's
// RAM only - use odrivetool's save_configuration() to make them permanent.
//
// Units here are radians at the MOTOR shaft. Joint gear ratios live in Joint.
#pragma once

#include <Arduino.h>

#include "DCLabActuator.h"
#include "DCLabCan.h"

namespace dclab {

class ODriveMotor : public CanListener, public Actuator {
 public:
  enum AxisState : uint8_t {
    Undefined = 0,
    Idle = 1,
    ClosedLoop = 8,
  };

  ODriveMotor(CanBus& bus, uint8_t nodeId);

  bool begin() override;

  void enable() override;       // closed loop, holding velocity 0
  void disable() override;      // idle (no torque)
  void setPosition(float motorRad) override;        // smooth move (ODrive trap trajectory)
  void setVelocity(float motorRadPerSec) override;  // ramped (ODrive vel_ramp_rate)
  void setPositionStep(float motorRad) override;     // passthrough input mode: a true step
  void clearErrors() override;
  void requestFeedback();
  void requestBusVoltage();

  float position() const override;   // rad at the motor
  float velocity() const override;   // rad/s at the motor
  float busVoltage() const { return vbus_; }
  uint8_t state() const override { return state_; }
  uint32_t axisError() const override { return axisError_; }
  bool online() const override;
  bool hasFeedback() const override { return lastFeedbackMs_ != 0; }
  bool enabled() const override { return state_ == ClosedLoop; }
  ControlKind controlKind() const override { return ControlKind::ODrive; }
  uint8_t nodeId() const { return nodeId_; }
  CanBus& bus() const { return bus_; }

  // Gains (RAM of the ODrive): pos_gain [(turn/s)/turn], vel_gain [Nm/(turn/s)], vel_int_gain [Nm/turn]
  bool setGains(JsonObjectConst gains, String& error) override;
  void writeGains(JsonObject out) const override;
  // Trapezoidal trajectory limits in motor rad/s and rad/s^2 (sent over CAN)
  void setMotionLimits(float maxVelocity, float maxAcceleration, float followingError) override;
  float target() const override { return enabled() && controlMode_ == 3 ? targetTurns_ * 6.28318530718f : NAN; }

  ODriveMotor* asODrive() override { return this; }
  const ODriveMotor* asODrive() const override { return this; }

  void onCanFrame(uint32_t id, const uint8_t* data, uint8_t length, bool remote) override;

 private:
  void send(uint8_t command, const void* data, uint8_t length, bool remote = false);
  void setControllerMode(uint32_t controlMode, uint32_t inputMode);
  void sendInputPosition(float turns);
  void sendInputVelocity(float turnsPerSec);

  CanBus& bus_;
  uint8_t nodeId_;
  bool started_ = false;

  volatile uint8_t state_ = Undefined;
  volatile uint32_t axisError_ = 0;
  volatile uint32_t lastHeartbeatMs_ = 0;
  volatile uint32_t lastFeedbackMs_ = 0;
  volatile float positionTurns_ = 0.0f;
  volatile float velocityTurns_ = 0.0f;
  volatile float vbus_ = 0.0f;
  uint32_t controlMode_ = 0;
  uint32_t inputMode_ = 0;
  float targetTurns_ = 0.0f;

  float trajVelocity_ = 0.0f;
  float trajAcceleration_ = 0.0f;
  float posGain_ = NAN;
  float velGain_ = NAN;
  float velIntGain_ = NAN;
};

}  // namespace dclab
