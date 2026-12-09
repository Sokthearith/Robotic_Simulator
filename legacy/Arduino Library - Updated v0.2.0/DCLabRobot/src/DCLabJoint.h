// A joint = optional motor (ODrive axis) + optional external encoder.
//
//   robot.addJoint("shoulder", motorA1).gearRatio(10).limitsDegrees(-90, 90);
//
// Mapping: motor angle = (joint angle + offset) x gearRatio x direction.
// With an external encoder (mounted on the joint output), position() comes from that encoder.
#pragma once

#include <Arduino.h>

#include "DCLabEncoder.h"
#include "DCLabODrive.h"

namespace dclab {

constexpr int kMaxJoints = 8;

class Joint {
 public:
  Joint() = default;

  Joint& gearRatio(float motorTurnsPerJointTurn);
  Joint& reversed(bool on = true);
  Joint& offset(float rad);
  Joint& limits(float minRad, float maxRad);
  Joint& limitsDegrees(float minDeg, float maxDeg);
  Joint& maxVelocity(float radPerSec);

  const char* name() const { return name_; }
  ODriveMotor* motor() const { return motor_; }
  Encoder* encoder() const { return encoder_; }
  bool hasMotor() const { return motor_ != nullptr; }
  bool hasExternalEncoder() const { return encoder_ != nullptr && encoder_->type() != EncoderType::None; }

  float position() const;         // rad (NAN when there is no feedback source)
  float positionDegrees() const;
  float velocity() const;         // rad/s

  bool enable();
  void disable();
  bool setPosition(float rad);    // clamped to limits
  bool setPositionDegrees(float deg);
  bool setVelocity(float radPerSec);
  void clearErrors();
  void zeroHere();                // current position becomes 0 (RAM only)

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

 private:
  friend class Robot;
  void setup(const char* name, ODriveMotor* motor, Encoder* encoder);

  char name_[16] = "";
  ODriveMotor* motor_ = nullptr;
  Encoder* encoder_ = nullptr;
  float gear_ = 1.0f;
  float direction_ = 1.0f;
  float offset_ = 0.0f;
  float min_ = 0.0f;
  float max_ = 0.0f;
  float maxVelocity_ = 0.0f;
};

}  // namespace dclab
