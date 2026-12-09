// A joint = optional motor (ODrive axis on CAN, or a LocalMotor on ESP32 pins)
//         + optional joint encoder (mounted on the joint output, after the gearbox).
//
//   robot.addJoint("shoulder", motorA1).gearRatio(10).limitsDegrees(-90, 90);
//
// Mapping: motor angle = (joint angle + offset) x gearRatio x direction.
//
// Two positions are reported for every joint, so they can be compared in the studio:
//   motor side   = motor encoder / gear ratio (or counted steps for an open-loop stepper)
//   joint encoder = the encoder on the joint output (if fitted)
// position() is the joint encoder when there is one, otherwise the motor side.
// The difference shows backlash, belt stretch, slip or a missed step.
//
// Zero after power-up (0.3.1):
//   absolute joint encoder (AS5047 / AS5600 on the joint): the stored encoder zero gives the
//     true angle at once; the motor side is aligned to it at startup and at every enable.
//   otherwise: home(rad) = the pose the joint is in when the board starts (e.g. against a stop).
#pragma once

#include <Arduino.h>

#include "DCLabActuator.h"
#include "DCLabEncoder.h"
#include "DCLabODrive.h"

namespace dclab {

constexpr int kMaxJoints = 8;

// Which sensor the local PID follows (ODrive motors always use their own encoder)
enum class Feedback : uint8_t {
  Motor,   // motor encoder (default, stiffest loop)
  Joint,   // joint encoder on the output (removes backlash from the final position, needs gentle gains)
};

class Joint {
 public:
  Joint() = default;

  Joint& gearRatio(float motorTurnsPerJointTurn);
  Joint& reversed(bool on = true);
  Joint& offset(float rad);
  Joint& limits(float minRad, float maxRad);
  Joint& limitsDegrees(float minDeg, float maxDeg);
  Joint& maxVelocity(float radPerSec);              // joint rad/s
  Joint& maxAcceleration(float radPerSec2);         // joint rad/s^2 (local motors, ODrive trajectory)
  Joint& followingError(float rad);                 // joint rad, local motors (0 = off)
  Joint& feedback(Feedback source);
  Joint& home(float rad);                           // power-on pose (joints without an absolute joint encoder)
  Joint& homeDegrees(float deg);

  const char* name() const { return name_; }
  Actuator* motor() const { return motor_; }
  ODriveMotor* odrive() const { return motor_ != nullptr ? motor_->asODrive() : nullptr; }
  Encoder* encoder() const { return encoder_; }
  bool hasMotor() const { return motor_ != nullptr; }
  bool hasExternalEncoder() const { return encoder_ != nullptr && encoder_->type() != EncoderType::None; }

  float position() const;         // rad (NAN when there is no feedback source)
  float positionDegrees() const;
  float velocity() const;         // rad/s
  float motorSidePosition() const;     // rad at the joint, from the motor (NAN if none)
  float jointEncoderPosition() const;  // rad at the joint, from the joint encoder (NAN if none)
  float target() const;           // rad at the joint, current setpoint (NAN if none)
  float controlOutput() const;    // controller output of a local motor (NAN otherwise)

  bool enable();
  void disable();
  bool setPosition(float rad);    // clamped to limits
  bool setPositionDegrees(float deg);
  bool setPositionStep(float rad);  // no motion profile (step-response test)
  bool setVelocity(float radPerSec);
  void clearErrors();
  void zeroHere(float atRad = 0.0f);   // current position becomes atRad (RAM; the studio can save it)
  void service(uint32_t nowUs);   // local control loop, called by robot.update()
  void applyMotionLimits();       // pushes velocity/acceleration limits to the motor

  bool online() const;
  bool enabled() const;
  bool faulted() const;
  const char* faultText() const;

  float gear() const { return gear_; }
  float direction() const { return direction_; }
  float offsetRad() const { return offset_; }
  float minRad() const { return min_; }
  float maxRad() const { return max_; }
  float maxVelocityRad() const { return maxVelocity_; }
  float maxAccelerationRad() const { return maxAcceleration_; }
  float followingErrorRad() const { return followingError_; }
  Feedback feedbackSource() const { return feedback_; }
  float homeRad() const { return home_; }
  bool hasAbsoluteJointEncoder() const { return hasExternalEncoder() && encoder_->isAbsolute(); }

 private:
  friend class Robot;
  void setup(const char* name, Actuator* motor, Encoder* encoder);

  char name_[16] = "";
  Actuator* motor_ = nullptr;
  Encoder* encoder_ = nullptr;
  float gear_ = 1.0f;
  float direction_ = 1.0f;
  float offset_ = 0.0f;
  float min_ = 0.0f;
  float max_ = 0.0f;
  float maxVelocity_ = 0.0f;
  float maxAcceleration_ = 0.0f;
  float followingError_ = 0.0f;
  Feedback feedback_ = Feedback::Motor;
  float home_ = NAN;
  bool startupSynced_ = false;

  void syncAtStartup();
  void alignToJointEncoder();
};

}  // namespace dclab
