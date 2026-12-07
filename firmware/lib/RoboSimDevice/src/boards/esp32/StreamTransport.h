// StreamTransport: ITransport over an Arduino Stream (HardwareSerial,
// USB CDC, WiFiClient). The three methods map one to one onto Stream's.
#pragma once

#if !defined(ARDUINO)
#error "StreamTransport needs the Arduino core (Stream)"
#endif

#include <Arduino.h>

#include "../../device/ITransport.h"

namespace robosim {
namespace esp32 {

class StreamTransport : public ITransport {
 public:
  explicit StreamTransport(Stream& stream) : stream_(stream) {}

  int available() override { return stream_.available(); }
  int read() override { return stream_.read(); }  // -1 when empty, never blocks
  size_t write(const uint8_t* data, size_t length) override {
    return stream_.write(data, length);
  }

 private:
  Stream& stream_;
};

}  // namespace esp32
}  // namespace robosim
