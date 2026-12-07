// IEncoder: one position sensor (HARDWARE_ABSTRACTION.md §6).
//
// Encoder settings (type, CPR) are given once, at construction or by
// CONFIGURE_JOINT; after that a caller only reads position() and velocity().
#pragma once

#include <stdint.h>

namespace robosim {

class IEncoder {
 public:
  virtual ~IEncoder() = default;

  /// Start the hardware. false: the sensor didn't answer (it will report unhealthy).
  virtual bool begin() = 0;
  /// Called once per control tick, before reading, with the tick length (s).
  /// A driver samples its counter here and estimates velocity. Optional.
  virtual void update(float /*dt*/) {}
  /// Raw counts, for diagnostics.
  virtual int32_t readCounts() const = 0;
  /// Position at the actuator output (rad, or m for a linear actuator). Not zeroed:
  /// SET_ZERO is applied by the Channel.
  virtual float position() const = 0;
  /// Velocity (rad/s or m/s).
  virtual float velocity() const = 0;
  /// false: the sensor is lost, jumped implausibly, or the magnet is missing.
  virtual bool healthy() const = 0;
};

}  // namespace robosim
