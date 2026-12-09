// As5047Encoder: IEncoder for an AS5047P / AS5047D / AS5048A magnetic encoder
// on the ESP32's SPI bus (Phase 7; encoder type "as5047_spi"): 14 bits,
// 16384 counts per turn, absolute within a turn.
//
// Wiring: the board's VSPI pins (SCK 18, MISO 19, MOSI 23 on an ESP32
// DevKit), one CS pin per encoder; several encoders (and an MCP2515) share
// the bus. 3.3 V: set the AS5047's supply jumper for 3.3 V.
//
// Each tick sends one 16-bit frame, "read ANGLECOM" (0xFFFF, parity included),
// at 4 MHz, SPI mode 1. The sensor answers a request in the NEXT frame, so the
// angle is one tick (1 ms) old. A reply with a parity error or the error flag
// (bit 14) is a failed reading (AbsoluteEncoderBase: three in a row and it
// is unhealthy). Multi-turn counting, velocity and health:
// AbsoluteEncoderBase.
//
// Threading: update() runs in the control task, under the board lock. The
// Arduino SPI driver locks the bus per transaction, so other SPI users in
// other tasks are safe.
#pragma once

#if !defined(ESP_PLATFORM) || !defined(ARDUINO)
#error "boards/esp32/As5047Encoder needs an ESP32 with the Arduino core"
#endif

#include <stdint.h>

#include "../../channel/AbsoluteEncoderBase.h"

class SPIClass;

namespace robosim {
namespace esp32 {

struct As5047Config {
  int cs_pin = -1;
  /// Count the other way.
  bool invert = false;
  /// nullptr: the Arduino core's `SPI` (VSPI, default pins).
  SPIClass* spi = nullptr;
  uint32_t clock_hz = 4000000;
};

class As5047Encoder : public AbsoluteEncoderBase {
 public:
  static constexpr uint16_t kCountsPerRev = 16384;
  /// "Read register 0x3FFF (ANGLECOM)", with its even-parity bit.
  static constexpr uint16_t kReadAngle = 0xFFFF;

  explicit As5047Encoder(const As5047Config& config)
      : AbsoluteEncoderBase(kCountsPerRev, config.invert), config_(config) {}
  As5047Encoder(const As5047Encoder&) = delete;
  As5047Encoder& operator=(const As5047Encoder&) = delete;

 protected:
  bool startHardware() override;
  bool readRaw(uint16_t* raw) override;

 private:
  As5047Config config_;
  bool started_ = false;
};

}  // namespace esp32
}  // namespace robosim
