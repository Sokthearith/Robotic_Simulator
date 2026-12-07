// PosixBoard: the PC build's IBoard. A monotonic clock, an E-stop "input"
// set by the `estop on|off` test hook, a fixed unique id and a 24 V bus (as
// FakeDevice reports). poll() and controlTick() run on one thread here, so the
// lock stays a no-op (see device/Device.h).
#pragma once

#include <stdint.h>
#include <time.h>

#include "RoboSimDevice.h"

namespace native_device {

class PosixBoard : public robosim::IBoard {
 public:
  uint64_t micros() override {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000u + static_cast<uint64_t>(ts.tv_nsec) / 1000u;
  }
  bool estopActive() override { return estop; }
  const char* uid() override { return "NATIVE0001"; }
  bool vbus(double* volts) override {
    *volts = 24.0;
    return true;
  }

  /// The E-stop input (the `estop` hook). The device latches it at its next poll().
  bool estop = false;
};

}  // namespace native_device
