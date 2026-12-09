// One ODrive axis on CAN (CANSimple protocol, ODrive firmware 0.5.x as used by
// the MKS ODrive Mini). Every axis has its own node id (0-63):
// MKS ODrive Mini = one motor per board (axis0): board A = 0, board B = 1, ...
// Set once with odrivetool (fw 0.5.1):  odrv0.axis0.config.can_node_id = 1
// and park the unused axis1 on a free id per board (e.g. 62, 63).
//
// Units here are radians at the MOTOR shaft. Joint gear ratios live in Joint.
#pragma once

#include <Arduino.h>

#include "DCLabCan.h"

namespace dclab {

class ODriveMotor : public CanListener {
 public:
  enum AxisState : uint8_t {
    Undefined = 0,
    Idle = 1,
    ClosedLoop = 8,
  };

  ODriveMotor(CanBus& bus, uint8_t nodeId);

  bool begin();

  void enable();       // closed loop, holding velocity 0
  void disable();      // idle (no torque)
  void setPosition(float motorRad);        // smooth move (ODrive trap trajectory)
  void setVelocity(float motorRadPerSec);  // ramped (ODrive vel_ramp_rate)
  void clearErrors();
  void requestFeedback();
  void requestBusVoltage();

  float position() const;   // rad at the motor
  float velocity() const;   // rad/s at the motor
  float busVoltage() const { return vbus_; }
  uint8_t state() const { return state_; }
  uint32_t axisError() const { return axisError_; }
  bool online() const;
  bool hasFeedback() const { return lastFeedbackMs_ != 0; }
  bool enabled() const { return state_ == ClosedLoop; }
  uint8_t nodeId() const { return nodeId_; }
  CanBus& bus() const { return bus_; }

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
};

}  // namespace dclab
