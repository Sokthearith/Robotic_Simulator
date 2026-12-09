// The native builds compile every library source: this file is empty there.
#if defined(ESP_PLATFORM) && defined(ARDUINO)

#include "As5600Encoder.h"

#include <Arduino.h>
#include <Wire.h>

namespace robosim {
namespace esp32 {

namespace {
constexpr uint16_t kTimeoutMs = 2;
}

bool As5600Encoder::startHardware() {
  if (started_) {
    return true;
  }
  if (config_.wire == nullptr) {
    config_.wire = &Wire;
  }
  if (!config_.wire->begin()) {  // the default pins; true if it already runs
    return false;
  }
  config_.wire->setClock(config_.clock_hz);
  config_.wire->setTimeOut(kTimeoutMs);
  started_ = true;
  return true;
}

bool As5600Encoder::readRaw(uint16_t* raw) {
  if (!started_) {
    return false;
  }
  TwoWire& wire = *config_.wire;
  wire.beginTransmission(kAddress);
  wire.write(kStatusRegister);
  if (wire.endTransmission(false) != 0) {
    return false;
  }
  if (wire.requestFrom(kAddress, static_cast<uint8_t>(3)) != 3) {
    return false;
  }
  const uint8_t status = static_cast<uint8_t>(wire.read());
  const uint8_t high = static_cast<uint8_t>(wire.read());
  const uint8_t low = static_cast<uint8_t>(wire.read());
  return magnetic::as5600Decode(status, high, low, raw);
}

}  // namespace esp32
}  // namespace robosim

#endif  // ESP_PLATFORM && ARDUINO
