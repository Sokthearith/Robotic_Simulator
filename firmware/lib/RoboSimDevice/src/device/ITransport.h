// ITransport: the byte link to the host (HARDWARE_ABSTRACTION.md §6).
//
// The device only moves bytes through it; framing and messages are the
// codec's job (protocol/). Implementations:
// - an Arduino `Stream` adapter (Serial, WiFiClient): the three methods map
//   one to one onto Stream::available(), read() and write(buf, len);
// - a file descriptor (a pseudo-terminal on the PC build), non-blocking;
// - MemoryTransport in the tests.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace robosim {

class ITransport {
 public:
  virtual ~ITransport() = default;

  /// Bytes that read() can return now without blocking (0 when none).
  virtual int available() = 0;
  /// The next received byte (0..255), or -1 when there is none. Never blocks.
  virtual int read() = 0;
  /// Send `length` bytes. Returns how many were taken; fewer than `length`
  /// means the rest was dropped (the device counts it, the host retries).
  /// It may block briefly (a full UART buffer), never indefinitely.
  virtual size_t write(const uint8_t* data, size_t length) = 0;

  /// Clients served so far, on a link that has clients (TCP: a new connection
  /// is a new session, which starts in protocol v0, ADR-0020). A serial link
  /// keeps the default, 0. TcpServerTransport and PosixTcpTransport override
  /// it with their counter of the same name.
  virtual uint32_t clients() const { return 0; }
};

}  // namespace robosim
