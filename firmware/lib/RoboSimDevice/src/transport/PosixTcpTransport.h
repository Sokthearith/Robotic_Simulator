// PosixTcpTransport: the device end of a TCP link on a PC (Linux, macOS), as
// an ITransport. native_device --tcp serves the protocol with it, the way a
// Wi-Fi board does with TcpServerTransport, and by the same rules
// (TcpCommon.h): one client at a time, `# busy` and a clean close for a
// second one, a client that goes away frees the slot for the next.
//
// It listens on 127.0.0.1 unless told otherwise (a PC program has no business
// on the network by default). Every socket is non-blocking: reads come from a
// buffer filled by non-blocking recv()s, writes go into an output buffer that
// flush() empties as the socket takes it. A line that doesn't fit the output
// buffer (the client stopped reading long ago) is dropped whole, so the host
// never sees half a line. TCP_NODELAY is on: a short line goes out at once.
//
// Turning a client away is P4-T1's sequence (backend/.../transports/tcp.py):
// send `# busy`, shutdown(SHUT_WR), read and discard what the client sends
// until it closes or tcp::kBusyLingerMs have passed, then close. That last
// part runs in poll(), between device polls, never in one blocking wait.
//
// Only the PC builds compile it (POSIX sockets); a board build gets an empty
// file. No heap after listen(): the buffers are members.
#pragma once

#if defined(ARDUINO)
#error "PosixTcpTransport is for the PC build; a board uses TcpServerTransport"
#endif

#include <stddef.h>
#include <stdint.h>
#include <sys/select.h>

#include <string>

#include "../device/ITransport.h"
#include "TcpCommon.h"

namespace robosim {

class PosixTcpTransport : public ITransport {
 public:
  /// Bytes held for a slow reader before whole lines are dropped.
  static constexpr size_t kOutputCapacity = 64 * 1024;
  /// Turned-away clients waiting to close; when full, the oldest is closed at once.
  static constexpr size_t kMaxLeaving = 4;
  /// New connections accepted per poll at most.
  static constexpr int kMaxAcceptsPerPoll = 8;

  PosixTcpTransport() = default;
  ~PosixTcpTransport() override;
  PosixTcpTransport(const PosixTcpTransport&) = delete;
  PosixTcpTransport& operator=(const PosixTcpTransport&) = delete;

  /// Listen on `host` (an IPv4 or IPv6 address, or a name) and `port` (0: any
  /// free one, see port()). false, with `error` set, when it can't.
  bool listen(const char* host, uint16_t port, std::string* error);
  /// The port listened on.
  uint16_t port() const { return port_; }
  /// `host:port` as numbers, an IPv6 address in brackets: `[::1]:5757`
  /// (the backend's format_address()).
  const std::string& address() const { return address_; }

  /// Look after the connections: read the client (noticing when it goes
  /// away), accept a new one or turn it away, close turned-away clients that
  /// are done. available() calls it; never blocks.
  void poll();
  /// Write what the client's socket takes now, without blocking.
  void flush();
  /// Whether output is waiting for the socket to take it.
  bool pending() const { return client_ >= 0 && out_len_ > out_pos_; }
  /// Add every socket worth waiting on to `readable` / `writable`; returns the
  /// highest descriptor added (or `top`, if higher), for select().
  int addTo(fd_set* readable, fd_set* writable, int top) const;
  /// Stop listening and close every connection.
  void close();

  /// Whether a client is connected now.
  bool connected() const { return client_ >= 0; }
  /// Clients served so far (turned-away ones not counted).
  uint32_t clients() const override { return clients_; }
  /// Connections answered `# busy` because a client was already connected.
  uint32_t turnedAway() const { return turned_away_; }
  /// Turned-away clients not closed yet.
  size_t leaving() const;

  // ITransport
  int available() override;
  int read() override;
  /// To the connected client. With none, the bytes are gone, as on a UART
  /// with no cable: that isn't an error, so all of them count as taken.
  size_t write(const uint8_t* data, size_t length) override;

 private:
  struct Leaving {
    int fd = -1;
    uint64_t since_ms = 0;
  };

  void accept(uint64_t now_ms);
  void turnAway(int fd, uint64_t now_ms);
  /// Read what the client sent into the input buffer; drops a client that closed.
  void fill();
  void dropClient();
  void compactOutput();

  int listen_ = -1;
  int client_ = -1;
  uint16_t port_ = 0;
  std::string address_;
  bool newline_pending_ = false;
  uint32_t clients_ = 0;
  uint32_t turned_away_ = 0;
  Leaving leaving_[kMaxLeaving];
  uint8_t in_[4096] = {};
  size_t in_len_ = 0;
  size_t in_pos_ = 0;
  uint8_t out_[kOutputCapacity] = {};
  size_t out_len_ = 0;
  size_t out_pos_ = 0;
};

}  // namespace robosim
