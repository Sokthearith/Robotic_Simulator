// TwaiCanBus: ICanBus on the ESP32's own CAN controller (TWAI) and a
// transceiver such as a TJA1050 or an MCP2562 (ADR-0014,
// docs/boards/esp32-can-odrive.md).
//
// - The ESP-IDF TWAI driver (driver/twai.h) buffers frames in FreeRTOS
//   queues of its own: send() and receive() only touch the queues, with a
//   timeout of 0, so they never block the control tick.
// - Classic CAN, every id accepted (the ODrive channel filters by node id).
// - Bit rates 125k, 250k, 500k and 1M (the ODrive's are 125k..1M; the
//   owner's bench runs 250k).
// - Bus off: the controller stops sending; healthy() turns false within
//   kStatusPeriodMs, recovery starts at once, and the bus restarts when the
//   controller has seen the 128 × 11 recessive bits CAN asks for. The ODrive
//   channel latches DRIVER meanwhile (its rule for an unhealthy bus).
// - The driver is installed once, for TWAI controller 0, so there is one
//   TwaiCanBus per board.
//
// The ESP-IDF 6 Arduino core marks this driver (driver/twai.h) "legacy": it
// still works, and TwaiCanBus.cpp silences the deprecation warning. Moving
// to esp_twai.h (the new one) changes only TwaiCanBus.cpp.
#pragma once

#if !defined(ESP_PLATFORM)
#error "boards/esp32/can builds only for an ESP32 (PlatformIO env esp32_odrive)"
#endif

#include <stdint.h>

#include "../../../can/ICanBus.h"

namespace robosim {
namespace esp32 {

class TwaiCanBus : public ICanBus {
 public:
  struct Config {
    int tx_pin = 5;  ///< to the transceiver's TXD (CTX)
    int rx_pin = 4;  ///< from the transceiver's RXD (CRX)
    /// bit/s: 125000, 250000, 500000 or 1000000; begin() refuses others.
    uint32_t bitrate = 250000;
    uint8_t tx_queue = 32;  ///< frames
    uint8_t rx_queue = 64;  ///< frames
  };

  /// How often the controller's state is read (bus off, error counters).
  static constexpr uint32_t kStatusPeriodMs = 100;

  explicit TwaiCanBus(const Config& config) : config_(config) {}
  /// The usual settings, queues at their defaults.
  TwaiCanBus(int tx_pin, int rx_pin, uint32_t bitrate) : config_(make(tx_pin, rx_pin, bitrate)) {}
  TwaiCanBus(const TwaiCanBus&) = delete;
  TwaiCanBus& operator=(const TwaiCanBus&) = delete;

  bool begin() override;
  bool send(const CanFrame& frame) override;
  bool receive(CanFrame* frame) override;
  bool healthy() const override { return healthy_; }
  CanBusStats stats() const override { return stats_; }

  const Config& config() const { return config_; }
  /// The controller's error counters at the last status read.
  uint32_t txErrors() const { return tx_errors_; }
  uint32_t rxErrors() const { return rx_errors_; }

 private:
  static Config make(int tx_pin, int rx_pin, uint32_t bitrate) {
    Config c;
    c.tx_pin = tx_pin;
    c.rx_pin = rx_pin;
    c.bitrate = bitrate;
    return c;
  }
  /// Read the controller's state (at most every kStatusPeriodMs unless
  /// `force`): track bus off, start recovery, restart after it.
  void refresh(bool force);

  Config config_;
  bool installed_ = false;
  bool running_ = false;
  bool recovering_ = false;
  bool healthy_ = false;
  uint32_t last_status_ms_ = 0;
  uint32_t tx_errors_ = 0;
  uint32_t rx_errors_ = 0;
  CanBusStats stats_;
};

}  // namespace esp32
}  // namespace robosim
