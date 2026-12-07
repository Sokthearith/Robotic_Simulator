#include "pty_transport.h"

#include <errno.h>
#include <fcntl.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>

namespace native_device {

PtyTransport::~PtyTransport() { close(); }

bool PtyTransport::open(std::string* error) {
  int master = -1;
  int slave = -1;
  auto fail = [&](const char* step) {
    *error = std::string(step) + ": " + strerror(errno);
    if (slave >= 0) ::close(slave);
    if (master >= 0) ::close(master);
    return false;
  };
  master = posix_openpt(O_RDWR | O_NOCTTY);
  if (master < 0) return fail("posix_openpt");
  if (grantpt(master) != 0) return fail("grantpt");
  if (unlockpt(master) != 0) return fail("unlockpt");
  const char* name = ptsname(master);
  if (name == nullptr) return fail("ptsname");
  const std::string path = name;  // ptsname's buffer is static
  slave = ::open(path.c_str(), O_RDWR | O_NOCTTY);
  if (slave < 0) return fail("open");
  struct termios tio;
  if (tcgetattr(slave, &tio) != 0) return fail("tcgetattr");
  cfmakeraw(&tio);  // as tty.setraw() in FakeDevice: a UART has no line editing
  if (tcsetattr(slave, TCSANOW, &tio) != 0) return fail("tcsetattr");
  const int flags = fcntl(master, F_GETFL);
  if (flags < 0 || fcntl(master, F_SETFL, flags | O_NONBLOCK) != 0) return fail("fcntl");
  fcntl(master, F_SETFD, FD_CLOEXEC);
  fcntl(slave, F_SETFD, FD_CLOEXEC);
  master_ = master;
  slave_ = slave;
  port_ = path;
  return true;
}

void PtyTransport::close() {
  if (master_ >= 0) ::close(master_);
  if (slave_ >= 0) ::close(slave_);
  master_ = slave_ = -1;
}

int PtyTransport::available() {
  if (in_pos_ < in_len_) return static_cast<int>(in_len_ - in_pos_);
  in_pos_ = in_len_ = 0;
  if (master_ < 0) return 0;
  const ssize_t n = ::read(master_, in_, sizeof(in_));
  if (n <= 0) return 0;  // EAGAIN: nothing now. The held serial side means no EOF.
  in_len_ = static_cast<size_t>(n);
  return static_cast<int>(n);
}

int PtyTransport::read() {
  if (in_pos_ >= in_len_ && available() == 0) return -1;
  return in_[in_pos_++];
}

size_t PtyTransport::write(const uint8_t* data, size_t length) {
  if (master_ < 0) return 0;
  if (out_pos_ > 0 && kOutputCapacity - out_len_ < length) {  // make room
    memmove(out_, out_ + out_pos_, out_len_ - out_pos_);
    out_len_ -= out_pos_;
    out_pos_ = 0;
  }
  if (kOutputCapacity - out_len_ < length) {
    flush();
    if (out_pos_ > 0) {
      memmove(out_, out_ + out_pos_, out_len_ - out_pos_);
      out_len_ -= out_pos_;
      out_pos_ = 0;
    }
    if (kOutputCapacity - out_len_ < length) return 0;  // dropped whole; the device counts it
  }
  memcpy(out_ + out_len_, data, length);
  out_len_ += length;
  flush();  // most of the time the pty takes it at once
  return length;
}

void PtyTransport::flush() {
  while (master_ >= 0 && out_pos_ < out_len_) {
    const ssize_t n = ::write(master_, out_ + out_pos_, out_len_ - out_pos_);
    if (n <= 0) {
      if (n < 0 && errno == EINTR) continue;
      return;  // EAGAIN: the pty is full; the main loop waits for it to drain
    }
    out_pos_ += static_cast<size_t>(n);
  }
  if (out_pos_ == out_len_) out_pos_ = out_len_ = 0;
}

}  // namespace native_device
