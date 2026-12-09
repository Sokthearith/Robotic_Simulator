// Actuator: anything that turns a joint. Two families implement it:
//
//   ODriveMotor  - a smart driver on CAN (ODrive / MKS ODrive Mini). The driver runs
//                  its own control loop; the ESP32 only sends targets and gains.
//   LocalMotor   - a motor driven straight from the ESP32 pins (Step/Dir stepper,
//                  DC motor on a PWM H-bridge). The ESP32 reads the encoder itself
//                  and runs the PID loop. No CAN bus needed.
//
// Positions here are radians at the MOTOR shaft. Joint gear ratios live in Joint.
#pragma once

#include <Arduino.h>
#include <ArduinoJson.h>

namespace dclab {

class ODriveMotor;

// Who closes the position loop for this actuator (reported to the studio).
enum class ControlKind : uint8_t {
  None,       // no motor
  ODrive,     // the ODrive's cascaded position/velocity loop (gains: pos_gain, vel_gain, vel_int_gain)
  LocalPid,   // PID on the ESP32 with an encoder (gains: kp, ki, kd, kff, imax, omax)
  OpenLoop,   // stepper without encoder: position is counted steps (no gains)
};

const char* controlKindName(ControlKind kind);

class Actuator {
 public:
  virtual ~Actuator() = default;

  virtual bool begin() = 0;
  virtual void enable() = 0;
  virtual void disable() = 0;
  virtual void setPosition(float motorRad) = 0;
  virtual void setVelocity(float motorRadPerSec) = 0;
  // A true step (no motion profile) for step-response tests. Default: same as setPosition.
  virtual void setPositionStep(float motorRad) { setPosition(motorRad); }
  virtual void clearErrors() = 0;

  virtual float position() const = 0;        // rad at the motor (its own encoder / step count)
  virtual float velocity() const = 0;        // rad/s at the motor
  virtual bool hasFeedback() const = 0;
  virtual bool online() const = 0;
  virtual bool enabled() const = 0;
  virtual uint8_t state() const = 0;         // 1 idle, 8 closed loop (ODrive axis state numbers)
  virtual uint32_t axisError() const = 0;    // 0 = no error
  virtual ControlKind controlKind() const = 0;

  // Runs the control loop of local actuators; called from robot.update().
  virtual void service(uint32_t nowUs) { (void)nowUs; }

  // Motion limits in motor units (0 = keep the current value).
  virtual void setMotionLimits(float maxVelocity, float maxAcceleration, float followingError) {
    (void)maxVelocity;
    (void)maxAcceleration;
    (void)followingError;
  }

  // Controller gains as {"name": value}. Names depend on controlKind().
  virtual bool setGains(JsonObjectConst gains, String& error) {
    (void)gains;
    error = "this motor has no adjustable gains";
    return false;
  }
  virtual void writeGains(JsonObject out) const { (void)out; }

  // Live control values for the studio graphs (NAN when not available).
  virtual float target() const { return NAN; }   // motor rad, current setpoint
  virtual float output() const { return NAN; }   // controller output (DC: duty -1..1, stepper: rad/s)

  // Latched local fault (nullptr when none) - e.g. "FOLLOWING_ERROR", "ENCODER".
  virtual const char* faultCode() const { return nullptr; }
  virtual const char* faultText() const { return ""; }

  // Feedback from somewhere else (the joint encoder), in motor rad. NAN = use own feedback.
  virtual void setExternalFeedback(float motorRad) { (void)motorRad; }
  virtual bool acceptsExternalFeedback() const { return false; }

  // Hold the current position as the new setpoint (after zeroing or a feedback change).
  virtual void holdHere() {}

  virtual ODriveMotor* asODrive() { return nullptr; }
  virtual const ODriveMotor* asODrive() const { return nullptr; }
};

}  // namespace dclab
