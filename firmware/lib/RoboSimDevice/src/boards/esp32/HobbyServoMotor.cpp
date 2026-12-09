// The native builds compile every library source: this file is empty there.
#if defined(ESP_PLATFORM) && defined(ARDUINO)

#include "HobbyServoMotor.h"

#include <Arduino.h>

namespace robosim {
namespace esp32 {

bool HobbyServoMotor::begin() {
  if (attached_) {
    return true;
  }
  if (pin_ < 0 || !valid(settings())) {
    return false;
  }
  // Low before LEDC takes the pin, then duty 0: never a stray pulse.
  digitalWrite(pin_, LOW);
  pinMode(pin_, OUTPUT);
  if (!ledcAttach(static_cast<uint8_t>(pin_), kFrequencyHz, kResolutionBits)) {
    return false;
  }
  ledcWrite(static_cast<uint8_t>(pin_), 0);
  attached_ = true;
  setReady(true);
  return true;
}

void HobbyServoMotor::writePulse(uint16_t us) {
  if (!attached_) {
    return;
  }
  const uint32_t duty = (static_cast<uint32_t>(us) << kResolutionBits) / kPeriodUs;
  ledcWrite(static_cast<uint8_t>(pin_), duty);
}

void HobbyServoMotor::stopPulses() {
  if (attached_) {
    ledcWrite(static_cast<uint8_t>(pin_), 0);
  }
}

}  // namespace esp32
}  // namespace robosim

#endif  // ESP_PLATFORM && ARDUINO
