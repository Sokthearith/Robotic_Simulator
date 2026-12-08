// ICanBus: one CAN bus, whatever carries it (ADR-0014, HARDWARE_ABSTRACTION.md §6).
//
// The ODrive channel (odrive/ODriveChannel, P5-T11) talks to its drive through
// this interface only, so the same code runs on:
//   - TwaiCanBus     the ESP32's own CAN controller (TWAI) + a transceiver
//                    (TJA1050, MCP2562); boards/esp32/can/, P5-T11
//   - Mcp2515CanBus  an MCP2515 SPI module (autowp-mcp2515); boards/esp32/can/, P5-T11
//   - SimCanBus      an in-memory bus for the native tests and native_device,
//                    with simulated ODrives on it; sim/, P5-T10
//
// Rules for every back end:
// - send() and receive() never block: they return false at once when the
//   transmit queue is full or no frame is waiting. The control tick calls them.
// - Frames are classic CAN (not CAN FD): up to 8 data bytes. The ODrive's
//   CANSimple uses 11-bit (standard) ids; 29-bit ids are carried as given.
// - The bit rate, pins and crystal are the back end's construction settings
//   (board_config.h), not part of this interface.
// - Threading: one caller at a time, under the board lock (the Channel's
//   rule). A back end with an interrupt or a driver task buffers on its own.
//
// Pure C++, no Arduino headers: it builds on every target, AVR included.
#pragma once

#include <stdint.h>

namespace robosim {

/// One classic CAN frame.
struct CanFrame {
  /// The arbitration id: 11 bits (0..0x7FF), or 29 bits when `extended`.
  uint32_t id = 0;
  bool extended = false;
  /// A remote frame (RTR): no data, `len` is the length asked for. The
  /// ODrive 0.5 answers RTR requests for its Get_* messages.
  bool rtr = false;
  /// Data bytes, 0..8.
  uint8_t len = 0;
  uint8_t data[8] = {0, 0, 0, 0, 0, 0, 0, 0};
};

/// Counters for diagnostics (all since begin()).
struct CanBusStats {
  uint32_t sent = 0;          ///< frames handed to the bus
  uint32_t received = 0;      ///< frames returned by receive()
  uint32_t tx_dropped = 0;    ///< send() refused: queue full or bus off
  uint32_t rx_overruns = 0;   ///< frames lost because nobody read them in time
  uint32_t bus_errors = 0;    ///< error frames, arbitration or bit errors seen
};

class ICanBus {
 public:
  virtual ~ICanBus() = default;

  /// Start the controller with the back end's settings. false: the controller
  /// didn't answer or refused the settings (the bus then stays unhealthy).
  virtual bool begin() = 0;
  /// Queue one frame for sending. false: not queued (queue full, bus off,
  /// not begun, or `len` > 8); nothing was sent.
  virtual bool send(const CanFrame& frame) = 0;
  /// The oldest received frame, if any. false: none waiting.
  virtual bool receive(CanFrame* frame) = 0;
  /// false: not begun, bus off, or the controller reports a fault. A back end
  /// may recover from bus off on its own; healthy() says when it is back.
  virtual bool healthy() const = 0;
  virtual CanBusStats stats() const = 0;
  /// send(), but ahead of the frames already queued (not of one the
  /// controller already holds). For a safety command right after
  /// dropPending() (the ODrive channel's IDLE). The default: send().
  virtual bool sendFirst(const CanFrame& frame) { return send(frame); }
  /// Drop every standard-id frame queued but not yet sent whose
  /// `id & mask == match` (extended ids are never matched):
  /// those in a software queue, and the one in the controller's transmit
  /// buffer if it can be aborted. Frames that don't match keep their order.
  /// Called from the control tick, so it never blocks (a back end aborts
  /// with a register write, never a controller reset).
  /// How many were dropped. For the ODrive channel: when no node
  /// acknowledges (every drive unpowered) a controller retries its frame
  /// forever and the queue behind it waits, so a disabled axis drops its
  /// stale commands before it queues IDLE (SAFETY.md rule 1). The default:
  /// a back end without a queue of its own drops nothing.
  virtual uint8_t dropPending(uint32_t mask, uint32_t match) {
    (void)mask;
    (void)match;
    return 0;
  }
};

}  // namespace robosim
