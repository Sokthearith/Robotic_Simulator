// Mcp2515CanBus: ICanBus on an MCP2515 SPI CAN controller module (with its
// TJA1050 transceiver), through the autowp-mcp2515 library (ADR-0014,
// docs/boards/esp32-can-odrive.md).
//
// - Polled, no interrupt pin: receive() reads the chip's two receive
//   buffers over SPI (about 15 µs a frame at 10 MHz). The control tick reads
//   every millisecond, and at 250 kbit/s a frame takes about 0.5 ms on the
//   wire, so the two buffers are enough unless three frames land in one
//   millisecond; a lost frame counts in stats().rx_overruns. The ODrive
//   channel staggers its requests so replies don't bunch up.
// - send() puts the frame in an ordered software queue (CanTxFifo, 32
//   frames) and returns at once; a full queue is a refusal. The queue feeds
//   the chip through transmit buffer 0 only, one frame at a time, from
//   send() and receive(): the MCP2515 sends equal-priority buffers highest
//   number first, so using all three would reorder frames, and the ODrive's
//   enable sequence depends on their order. About one frame per control
//   tick (more when receive() runs several times), against ~0.5 ms a frame
//   on the wire at 250 kbit/s: enough for the ~420 frames/s of two axes.
// - dropPending(): removes matching frames from the software queue; if the
//   frame waiting in transmit buffer 0 matches, it is aborted by clearing
//   TXB0CTRL.TXREQ (one SPI BIT MODIFY, a few µs; autowp-mcp2515 keeps
//   modifyRegister private, so this class does that one transaction itself
//   with the library's SPI settings). A frame already on the wire finishes
//   or fails and isn't retried. With no other node on the bus to
//   acknowledge (every drive unpowered) the chip would retry it forever and
//   it would reach the drive at power-up. Nothing here blocks: the chip is
//   never reset outside begin().
// - Bus off: the MCP2515 recovers on its own; healthy() is false meanwhile
//   (read every kStatusPeriodMs) and the software queue is emptied, so no
//   stale command reaches the drive afterwards.
// - The module's crystal sets the timing: most blue modules carry 8 MHz
//   (the owner's), some 16 MHz. Bit rates 125k, 250k, 500k and 1M (1M needs
//   16 or 20 MHz).
// - The MCP2515 is a 5 V part on most modules: its SO (MISO) line needs a
//   divider to the ESP32's 3.3 V input (see the board doc).
//
// Only with the library: PlatformIO env esp32_odrive_mcp2515 adds
// autowp/autowp-mcp2515 and -D ROBOSIM_CAN_MCP2515. ROBOSIM_HAS_MCP2515 is
// 1 when this class exists.
#pragma once

#if !defined(ESP_PLATFORM)
#error "boards/esp32/can builds only for an ESP32 (PlatformIO env esp32_odrive_mcp2515)"
#endif

#if defined(ROBOSIM_CAN_MCP2515) || __has_include(<mcp2515.h>)
#define ROBOSIM_HAS_MCP2515 1

#include <SPI.h>
#include <mcp2515.h>
#include <stdint.h>

#include "../../../can/CanTxFifo.h"
#include "../../../can/ICanBus.h"

namespace robosim {
namespace esp32 {

class Mcp2515CanBus : public ICanBus {
 public:
  struct Config {
    int cs_pin = 5;
    int sck_pin = 18;
    int miso_pin = 19;  ///< through the 5 V → 3.3 V divider
    int mosi_pin = 23;
    /// bit/s: 125000, 250000, 500000 or 1000000; begin() refuses others.
    uint32_t bitrate = 250000;
    /// The module's crystal: 8000000, 16000000 or 20000000 Hz.
    uint32_t crystal_hz = 8000000;
    uint32_t spi_hz = 10000000;  ///< the MCP2515's maximum
  };

  /// How often the error flags are read (bus off, overruns).
  static constexpr uint32_t kStatusPeriodMs = 100;
  /// How often refresh() tries setUp() again on a chip that never came up.
  static constexpr uint32_t kSetupRetryMs = 1000;

  explicit Mcp2515CanBus(const Config& config, SPIClass& spi = SPI)
      : config_(config), spi_(spi) {}
  /// The usual settings: VSPI's default pins (SCK 18, MISO 19, MOSI 23).
  Mcp2515CanBus(int cs_pin, uint32_t bitrate, uint32_t crystal_hz, SPIClass& spi = SPI)
      : config_(make(cs_pin, bitrate, crystal_hz)), spi_(spi) {}
  ~Mcp2515CanBus() override;
  Mcp2515CanBus(const Mcp2515CanBus&) = delete;
  Mcp2515CanBus& operator=(const Mcp2515CanBus&) = delete;

  /// Starts SPI on the configured pins, resets the chip, sets the bit rate
  /// and normal mode. false: the chip didn't answer or the settings are
  /// not supported.
  bool begin() override;
  bool send(const CanFrame& frame) override;
  bool receive(CanFrame* frame) override;
  bool healthy() const override { return healthy_; }
  CanBusStats stats() const override { return stats_; }
  uint8_t dropPending(uint32_t mask, uint32_t match) override;
  bool sendFirst(const CanFrame& frame) override;

  const Config& config() const { return config_; }
  /// The MCP2515's EFLG register at the last status read.
  uint8_t errorFlags() const { return flags_; }
  /// Frames waiting in the software queue.
  uint8_t queued() const { return tx_.size(); }

 private:
  static Config make(int cs_pin, uint32_t bitrate, uint32_t crystal_hz) {
    Config c;
    c.cs_pin = cs_pin;
    c.bitrate = bitrate;
    c.crystal_hz = crystal_hz;
    return c;
  }
  void refresh(bool force);
  /// Hand the oldest queued frame to transmit buffer 0 if it is free.
  void pump();
  /// Reset the chip and set the bit rate and normal mode. Blocks for 10 to
  /// 20 ms (autowp's reset() waits): begin() only, and refresh() retrying a
  /// chip that never came up (at most once a second).
  bool setUp();
  /// SPI BIT MODIFY / READ, as autowp does them (its own are private).
  void bitModify(uint8_t address, uint8_t mask, uint8_t data);
  uint8_t readRegister(uint8_t address);

  Config config_;
  SPIClass& spi_;
  // The MCP2515 object touches its pins in its constructor, so it is built
  // in begin() (placement new), not at static-initialisation time.
  alignas(MCP2515) unsigned char storage_[sizeof(MCP2515)];
  MCP2515* mcp_ = nullptr;
  CanTxFifo tx_;
  CanFrame txb0_;  ///< the frame last loaded into transmit buffer 0
  bool healthy_ = false;
  bool configured_ = false;  ///< setUp() succeeded: healthy_ needs it
  uint32_t last_setup_ms_ = 0;
  uint8_t flags_ = 0;
  uint32_t last_status_ms_ = 0;
  CanBusStats stats_;
};

}  // namespace esp32
}  // namespace robosim

#endif  // the library is there
