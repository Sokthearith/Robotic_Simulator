// PassThroughController: the "controller" of a motor with its own position
// loop, an RC servo (Phase 7, ADR-0026). It hands the trajectory's setpoint
// to the motor as is (MotorCapabilities::position_output), so the device
// still limits speed and acceleration (the trajectory) and the servo only
// ever sees a smooth path.
#pragma once

#include "IController.h"

namespace robosim {

class PassThroughController : public IController {
 public:
  float update(float target, float /*measured*/, float /*dt*/) override { return target; }
  void reset() override {}
};

}  // namespace robosim
