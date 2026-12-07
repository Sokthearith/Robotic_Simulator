// SimAxis: one simulated channel, ready to use (tests, native_device).
#pragma once

#include "../channel/Channel.h"
#include "../channel/PidController.h"
#include "SimEncoder.h"
#include "SimMotor.h"

namespace robosim {

/// A SimMotor, a SimEncoder on it, a PidController and the Channel over them.
///
///     SimAxis axis;
///     axis.channel.begin();
///     every 1 ms: axis.tick(0.001f);
struct SimAxis {
  SimMotor motor;
  SimEncoder encoder;
  PidController pid;
  Channel channel;

  explicit SimAxis(float max_output = SimMotor::kDefaultMaxOutput, float position = 0.0f)
      : motor(max_output, position), encoder(motor), pid(), channel(motor, encoder, pid) {}
  SimAxis(const SimAxis&) = delete;
  SimAxis& operator=(const SimAxis&) = delete;

  /// One control tick: the physics moves with the last output, then the channel runs.
  void tick(float dt) {
    motor.step(dt);
    channel.update(dt);
  }
};

}  // namespace robosim
