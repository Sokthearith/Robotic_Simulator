// The rules every TCP transport of the device follows (ADR-0010,
// DEVICE_PROTOCOL.md §1 "Transports"). Shared by TcpServerTransport (Arduino
// WiFiServer) and PosixTcpTransport (the PC build), so both behave as the
// backend's reference device end, TcpServerTransport in
// backend/.../hardware/transports/tcp.py:
//
// - the same protocol v0 bytes as over serial;
// - the device listens, on port 5757 unless its board config says otherwise;
// - one client at a time: a second connection gets the line `# busy` and is
//   closed, without a TCP reset that could lose that line (see kBusyLingerMs);
// - a client that goes away is a silent host: the watchdog stops the motors
//   as over serial, the slot is freed and the next client is accepted. A line
//   the old client left half-written is ended with a newline, so it can't run
//   into the next client's first line (the decoder drops it without a reply).
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace robosim {
namespace tcp {

/// The port a device listens on unless its board config sets another (ADR-0010).
constexpr uint16_t kDefaultPort = 5757;

/// What a second client is sent before it is closed: a debug line (§2), so a
/// host that doesn't know the convention just sees the connection close.
constexpr char kBusyLine[] = "# busy\n";
constexpr size_t kBusyLineLength = sizeof(kBusyLine) - 1;

/// How long a turned-away client may take to close first. Closing a socket
/// that still has unread bytes (the client's HELLO, sent before it read
/// `# busy`) makes the OS send a reset, and a reset can throw away the busy
/// line before the client reads it. So the device sends `# busy`, closes its
/// sending side where it can, reads and discards what the client sends, and
/// closes once the client has closed or this much time has passed. It never
/// waits for this in one go: the turned-away client is looked after between
/// polls, so the connected client and the watchdog never wait for it.
constexpr unsigned long kBusyLingerMs = 200;

}  // namespace tcp
}  // namespace robosim
