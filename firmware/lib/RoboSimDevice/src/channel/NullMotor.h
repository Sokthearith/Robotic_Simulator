// NullMotor: "no motor", for an encoder-only channel (Phase 7, ADR-0026).
//
// A channel built with it only measures: CAPABILITIES lists the motor type
// "none", and ENABLE, SET_POSITION, SET_VELOCITY and TEST_MOVE are refused
// with NACK NO_MOTOR (MotorCapabilities::present() is false).
#pragma once

#include "IMotor.h"

namespace robosim {

class NullMotor : public IMotor {
 public:
  void enable() override {}
  void disable() override {}
  bool enabled() const override { return false; }
  void setOutput(float) override {}
  MotorCapabilities capabilities() const override {
    MotorCapabilities c;
    c.max_output = 0.0f;  // present() is false
    return c;
  }
};

}  // namespace robosim
