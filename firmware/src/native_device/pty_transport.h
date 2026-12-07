// PtyTransport: the device end of a pseudo-terminal, as an ITransport.
//
// The PC build's serial port: open() makes a pty pair, puts the serial side in
// raw mode (no echo, no newline translation, as a UART is) and returns its
// path, e.g. /dev/pts/7, which the backend opens like any serial port. Like
// FakeDevice's PtyTransport (backend/.../transports/pty.py), it holds the
// serial side open too, so the pty lives while nobody is connected and the
// device doesn't notice a host that comes and goes, as a real board doesn't.
//
// Never blocks: reads come from a buffer filled by non-blocking read()s, and
// writes go into an output buffer that flush() empties as the pty takes it.
// A line that doesn't fit the output buffer (nobody has read for a long time)
// is dropped whole, so the host never sees half a line.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include <string>

#include "RoboSimDevice.h"

namespace native_device {

class PtyTransport : public robosim::ITransport {
 public:
  /// Bytes held for a slow reader before whole lines are dropped.
  static constexpr size_t kOutputCapacity = 64 * 1024;

  PtyTransport() = default;
  ~PtyTransport() override;
  PtyTransport(const PtyTransport&) = delete;
  PtyTransport& operator=(const PtyTransport&) = delete;

  /// Create the pty. false (with `error` set) when it can't.
  bool open(std::string* error);
  /// The serial side's path, for the host to open.
  const std::string& port() const { return port_; }
  /// The master's file descriptor, to wait on.
  int fd() const { return master_; }
  /// Whether output is waiting for the pty to take it.
  bool pending() const { return out_len_ > out_pos_; }
  /// Write what the pty takes now, without blocking.
  void flush();
  void close();

  // ITransport
  int available() override;
  int read() override;
  size_t write(const uint8_t* data, size_t length) override;

 private:
  int master_ = -1;
  int slave_ = -1;
  std::string port_;
  uint8_t in_[4096] = {};
  size_t in_len_ = 0;
  size_t in_pos_ = 0;
  uint8_t out_[kOutputCapacity] = {};
  size_t out_len_ = 0;
  size_t out_pos_ = 0;
};

}  // namespace native_device
