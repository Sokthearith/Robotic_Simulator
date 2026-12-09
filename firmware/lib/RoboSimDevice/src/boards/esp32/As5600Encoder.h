// As5600Encoder: IEncoder for an AS5600 magnetic encoder on the ESP32's I2C
// bus (Phase 7; encoder type "as5600"): 12 bits, 4096 counts per turn,
// absolute within a turn.
//
// Wiring: SDA 21, SCL 22 on an ESP32 DevKit (the Arduino core's `Wire`),
// 3.3 V. The AS5600's address is fixed (0x36): one per I2C bus. A second
// one needs the second bus (Wire1, As5600Config::wire) or an I2C multiplexer.
//
// Each tick reads STATUS, RAW ANGLE high and low (registers 0x0B..0x0D) in
// one 3-byte read at 400 kHz (about 0.15 ms). No magnet (STATUS bit MD
// clear), a NACK or a short read is a failed reading (AbsoluteEncoderBase:
// three in a row and it is unhealthy). The bus timeout is 2 ms, so a dead
// bus can't stall the 1 kHz control task for long.
//
// Threading: update() runs in the control task, under the board lock. The
// Arduino Wire driver locks the bus per transaction.
#pragma once

#if !defined(ESP_PLATFORM) || !defined(ARDUINO)
#error "boards/esp32/As5600Encoder needs an ESP32 with the Arduino core"
#endif

#include <stdint.h>

#include "../../channel/AbsoluteEncoderBase.h"

class TwoWire;

namespace robosim {
namespace esp32 {

struct As5600Config {
  /// Count the other way.
  bool invert = false;
  /// nullptr: the Arduino core's `Wire` (SDA 21, SCL 22).
  TwoWire* wire = nullptr;
  uint32_t clock_hz = 400000;
};

class As5600Encoder : public AbsoluteEncoderBase {
 public:
  static constexpr uint16_t kCountsPerRev = 4096;
  static constexpr uint8_t kAddress = 0x36;
  static constexpr uint8_t kStatusRegister = 0x0B;  ///< then RAW ANGLE 0x0C, 0x0D

  explicit As5600Encoder(const As5600Config& config)
      : AbsoluteEncoderBase(kCountsPerRev, config.invert), config_(config) {}
  As5600Encoder(const As5600Encoder&) = delete;
  As5600Encoder& operator=(const As5600Encoder&) = delete;

 protected:
  bool startHardware() override;
  bool readRaw(uint16_t* raw) override;

 private:
  As5600Config config_;
  bool started_ = false;
};

}  // namespace esp32
}  // namespace robosim
