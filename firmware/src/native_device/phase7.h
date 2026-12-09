// native_device's Phase 7 channels (--phase7, --servo CH, --encoder-only CH):
// an RC servo and an encoder-only channel, simulated, with the library's
// Channel, so the conformance checks run against the real channel code.
//
// - ServoAxis: a ServoMotorBase whose "pulses" are only recorded (SimServo),
//   its CommandedEncoder and a PassThroughController (motor "rc_servo",
//   encoder "commanded", ADR-0026). CONFIGURE_JOINT's motor settings
//   {min_us, max_us, range, park} (rad) are checked and applied by ServoSettingsIn.
// - EncoderOnlyAxis: a NullMotor and a SimEncoder on a shaft nothing drives
//   (motor "none"): ENABLE and motion are NACK NO_MOTOR. The `turn` hook moves it.
#pragma once

#include <stdio.h>

#include "RoboSimDevice.h"
#include "channel/CommandedEncoder.h"
#include "channel/NullMotor.h"
#include "channel/PassThroughController.h"
#include "channel/ServoMotorBase.h"
#include "protocol/decoder.h"

namespace native_device {

/// A servo whose pulses go nowhere: pulseUs() says what a board would send.
class SimServo : public robosim::ServoMotorBase {
 public:
  SimServo() : robosim::ServoMotorBase(robosim::ServoSettings{}) { setReady(true); }

 protected:
  void writePulse(uint16_t us) override { last_pulse_us_ = us; }
  void stopPulses() override { last_pulse_us_ = 0; }

 private:
  uint16_t last_pulse_us_ = 0;
};

/// CONFIGURE_JOINT's "motor" object for a servo: min_us and max_us (integers),
/// range and park (rad); any of them may be left out (the current value).
class ServoSettingsIn : public robosim::IDriverSettings {
 public:
  explicit ServoSettingsIn(robosim::ServoMotorBase& motor) : motor_(motor) {}

  bool configure(const char* motor, const char* /*encoder*/) override {
    reason_[0] = '\0';
    robosim::ServoSettings s = motor_.settings();
    int64_t us = 0;
    double x = 0.0;
    if (robosim::protocol::hasSetting(motor, "min_us")) {
      if (!robosim::protocol::settingInt(motor, "min_us", &us) || us < 0 || us > 65535) {
        return refuse("min_us must be an integer (µs)");
      }
      s.min_us = static_cast<uint16_t>(us);
    }
    if (robosim::protocol::hasSetting(motor, "max_us")) {
      if (!robosim::protocol::settingInt(motor, "max_us", &us) || us < 0 || us > 65535) {
        return refuse("max_us must be an integer (µs)");
      }
      s.max_us = static_cast<uint16_t>(us);
    }
    if (robosim::protocol::hasSetting(motor, "range")) {
      if (!robosim::protocol::settingNumber(motor, "range", &x)) return refuse("range must be a number (rad)");
      s.range = static_cast<float>(x);
    }
    if (robosim::protocol::hasSetting(motor, "park")) {
      if (!robosim::protocol::settingNumber(motor, "park", &x)) return refuse("park must be a number (rad)");
      s.park = static_cast<float>(x);
    }
    if (!robosim::ServoMotorBase::valid(s)) {
      return refuse("servo settings out of range (min_us < max_us, 400..2600 us, |park| <= range/2)");
    }
    return motor_.setSettings(s) || refuse("disable the servo first");
  }
  const char* refusal() const override { return reason_[0] != '\0' ? reason_ : nullptr; }

 private:
  bool refuse(const char* why) {
    snprintf(reason_, sizeof(reason_), "%s", why);
    return false;
  }

  robosim::ServoMotorBase& motor_;
  char reason_[96] = {};
};

struct ServoAxis {
  SimServo motor;
  robosim::CommandedEncoder<SimServo> encoder{motor};
  robosim::PassThroughController controller;
  robosim::Channel channel{motor, encoder, controller};
  ServoSettingsIn settings{motor};
};

struct EncoderOnlyAxis {
  robosim::SimMotor shaft;  // never powered: only the `turn` hook moves it
  robosim::SimEncoder encoder{shaft};
  robosim::NullMotor none;
  robosim::PidController pid;
  robosim::Channel channel{none, encoder, pid};
};

}  // namespace native_device
