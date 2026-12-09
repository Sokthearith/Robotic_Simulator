// The native builds compile every library source: this file is empty there.
#if defined(ESP_PLATFORM) && defined(ARDUINO)

#include "As5047Encoder.h"

#include <Arduino.h>
#include <SPI.h>

namespace robosim {
namespace esp32 {

bool As5047Encoder::startHardware() {
  if (started_) {
    return true;
  }
  if (config_.cs_pin < 0) {
    return false;
  }
  digitalWrite(config_.cs_pin, HIGH);  // deselected before it becomes an output
  pinMode(config_.cs_pin, OUTPUT);
  digitalWrite(config_.cs_pin, HIGH);
  if (config_.spi == nullptr) {
    config_.spi = &SPI;
  }
  config_.spi->begin();  // the default pins; does nothing if it already runs
  started_ = true;
  return true;
}

bool As5047Encoder::readRaw(uint16_t* raw) {
  if (!started_) {
    return false;
  }
  SPIClass& spi = *config_.spi;
  spi.beginTransaction(SPISettings(config_.clock_hz, MSBFIRST, SPI_MODE1));
  digitalWrite(config_.cs_pin, LOW);
  const uint16_t frame = spi.transfer16(kReadAngle);
  digitalWrite(config_.cs_pin, HIGH);
  spi.endTransaction();
  return magnetic::as5047Decode(frame, raw);
}

}  // namespace esp32
}  // namespace robosim

#endif  // ESP_PLATFORM && ARDUINO
