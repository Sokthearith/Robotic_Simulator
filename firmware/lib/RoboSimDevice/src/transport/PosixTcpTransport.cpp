// Board builds compile every library source too: this file is empty there,
// as boards/esp32/*.cpp is on the PC.
#if !defined(ARDUINO) && (defined(__unix__) || defined(__APPLE__))

#include "PosixTcpTransport.h"

#include <errno.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#ifndef MSG_NOSIGNAL  // macOS: native_device ignores SIGPIPE instead
#define MSG_NOSIGNAL 0
#endif

namespace robosim {

namespace {

uint64_t nowMs() {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<uint64_t>(ts.tv_sec) * 1000u + static_cast<uint64_t>(ts.tv_nsec) / 1000000u;
}

bool setNonBlocking(int fd) {
  const int flags = fcntl(fd, F_GETFL);
  if (flags < 0 || fcntl(fd, F_SETFL, flags | O_NONBLOCK) != 0) return false;
  fcntl(fd, F_SETFD, FD_CLOEXEC);
  return true;
}

/// Read and throw away what's waiting. false once the peer has closed (or the socket broke).
bool discardInput(int fd) {
  uint8_t sink[512];
  for (;;) {
    const ssize_t n = recv(fd, sink, sizeof(sink), 0);
    if (n > 0) continue;
    if (n == 0) return false;
    if (errno == EINTR) continue;
    return errno == EAGAIN || errno == EWOULDBLOCK;
  }
}

}  // namespace

PosixTcpTransport::~PosixTcpTransport() { close(); }

bool PosixTcpTransport::listen(const char* host, uint16_t port, std::string* error) {
  close();
  char service[8];
  snprintf(service, sizeof(service), "%u", static_cast<unsigned>(port));
  struct addrinfo hints;
  memset(&hints, 0, sizeof(hints));
  hints.ai_family = AF_UNSPEC;
  hints.ai_socktype = SOCK_STREAM;
  hints.ai_flags = AI_PASSIVE | AI_NUMERICSERV;
  struct addrinfo* found = nullptr;
  const int gai = getaddrinfo(host, service, &hints, &found);
  if (gai != 0) {
    *error = std::string(host) + ": " + gai_strerror(gai);
    return false;
  }
  int fd = -1;
  std::string last = "no address";
  for (struct addrinfo* a = found; a != nullptr && fd < 0; a = a->ai_next) {
    fd = socket(a->ai_family, a->ai_socktype, a->ai_protocol);
    if (fd < 0) {
      last = std::string("socket: ") + strerror(errno);
      continue;
    }
    const int one = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    if (bind(fd, a->ai_addr, a->ai_addrlen) != 0 || ::listen(fd, 4) != 0 || !setNonBlocking(fd)) {
      last = strerror(errno);
      ::close(fd);
      fd = -1;
    }
  }
  freeaddrinfo(found);
  if (fd < 0) {
    *error = last;
    return false;
  }

  struct sockaddr_storage bound;
  socklen_t length = sizeof(bound);
  char numeric_host[NI_MAXHOST];
  char numeric_port[NI_MAXSERV];
  if (getsockname(fd, reinterpret_cast<struct sockaddr*>(&bound), &length) != 0 ||
      getnameinfo(reinterpret_cast<struct sockaddr*>(&bound), length, numeric_host,
                  sizeof(numeric_host), numeric_port, sizeof(numeric_port),
                  NI_NUMERICHOST | NI_NUMERICSERV) != 0) {
    *error = std::string("getsockname: ") + strerror(errno);
    ::close(fd);
    return false;
  }
  listen_ = fd;
  port_ = static_cast<uint16_t>(atoi(numeric_port));
  const bool v6 = strchr(numeric_host, ':') != nullptr;
  address_ = (v6 ? "[" : "") + std::string(numeric_host) + (v6 ? "]:" : ":") + numeric_port;
  return true;
}

void PosixTcpTransport::close() {
  if (client_ >= 0) ::close(client_);
  for (Leaving& l : leaving_) {
    if (l.fd >= 0) ::close(l.fd);
    l.fd = -1;
  }
  if (listen_ >= 0) ::close(listen_);
  client_ = listen_ = -1;
  in_len_ = in_pos_ = out_len_ = out_pos_ = 0;
  newline_pending_ = false;
}

size_t PosixTcpTransport::leaving() const {
  size_t n = 0;
  for (const Leaving& l : leaving_) n += l.fd >= 0 ? 1 : 0;
  return n;
}

int PosixTcpTransport::addTo(fd_set* readable, fd_set* writable, int top) const {
  auto add = [&](int fd, fd_set* set) {
    FD_SET(fd, set);
    if (fd > top) top = fd;
  };
  if (listen_ >= 0) add(listen_, readable);
  if (client_ >= 0) {
    add(client_, readable);
    if (pending()) add(client_, writable);
  }
  for (const Leaving& l : leaving_) {
    if (l.fd >= 0) add(l.fd, readable);
  }
  return top;
}

void PosixTcpTransport::poll() {
  const uint64_t now = nowMs();
  if (client_ >= 0 && in_pos_ >= in_len_) fill();  // also notices a client that left
  accept(now);
  for (Leaving& l : leaving_) {
    if (l.fd < 0) continue;
    if (!discardInput(l.fd) || now - l.since_ms >= tcp::kBusyLingerMs) {
      ::close(l.fd);
      l.fd = -1;
    }
  }
}

void PosixTcpTransport::accept(uint64_t now_ms) {
  if (listen_ < 0) return;
  for (int i = 0; i < kMaxAcceptsPerPoll; ++i) {
    const int fd = ::accept(listen_, nullptr, nullptr);
    if (fd < 0) return;  // EAGAIN: nobody waiting (or a connection that died meanwhile)
    if (!setNonBlocking(fd)) {
      ::close(fd);
      continue;
    }
    const int one = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
#ifdef SO_NOSIGPIPE
    setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
#endif
    if (client_ >= 0) {
      turnAway(fd, now_ms);
      continue;
    }
    client_ = fd;
    in_len_ = in_pos_ = out_len_ = out_pos_ = 0;
    ++clients_;
  }
}

void PosixTcpTransport::turnAway(int fd, uint64_t now_ms) {
  ++turned_away_;
  Leaving* slot = nullptr;
  for (Leaving& l : leaving_) {
    if (l.fd < 0) {
      slot = &l;
      break;
    }
  }
  if (slot == nullptr) {  // all full: the one that has waited longest goes now
    slot = &leaving_[0];
    for (Leaving& l : leaving_) {
      if (l.since_ms < slot->since_ms) slot = &l;
    }
    ::close(slot->fd);
  }
  // A new socket's send buffer is empty: the 7 bytes go in at once.
  (void)send(fd, tcp::kBusyLine, tcp::kBusyLineLength, MSG_NOSIGNAL);
  shutdown(fd, SHUT_WR);
  slot->fd = fd;
  slot->since_ms = now_ms;
}

void PosixTcpTransport::fill() {
  in_pos_ = in_len_ = 0;
  for (;;) {
    const ssize_t n = recv(client_, in_, sizeof(in_), 0);
    if (n > 0) {
      in_len_ = static_cast<size_t>(n);
      return;
    }
    if (n < 0 && errno == EINTR) continue;
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return;  // nothing now
    dropClient();  // 0: the client closed; else reset or broken
    return;
  }
}

void PosixTcpTransport::dropClient() {
  if (client_ >= 0) ::close(client_);
  client_ = -1;
  in_len_ = in_pos_ = out_len_ = out_pos_ = 0;
  newline_pending_ = true;
}

int PosixTcpTransport::available() {
  poll();
  if (newline_pending_) return 1;
  return static_cast<int>(in_len_ - in_pos_);
}

int PosixTcpTransport::read() {
  if (newline_pending_) {  // ends a line the last client left half-written
    newline_pending_ = false;
    return '\n';
  }
  if (in_pos_ >= in_len_) {
    if (client_ < 0) return -1;
    fill();
    if (newline_pending_) return read();
    if (in_pos_ >= in_len_) return -1;
  }
  return in_[in_pos_++];
}

void PosixTcpTransport::compactOutput() {
  if (out_pos_ == 0) return;
  memmove(out_, out_ + out_pos_, out_len_ - out_pos_);
  out_len_ -= out_pos_;
  out_pos_ = 0;
}

size_t PosixTcpTransport::write(const uint8_t* data, size_t length) {
  if (client_ < 0) return length;
  if (kOutputCapacity - out_len_ < length) compactOutput();
  if (kOutputCapacity - out_len_ < length) {
    flush();
    if (client_ < 0) return length;
    compactOutput();
    if (kOutputCapacity - out_len_ < length) return 0;  // dropped whole; the device counts it
  }
  memcpy(out_ + out_len_, data, length);
  out_len_ += length;
  flush();  // most of the time the socket takes it at once
  return length;
}

void PosixTcpTransport::flush() {
  while (client_ >= 0 && out_pos_ < out_len_) {
    const ssize_t n = send(client_, out_ + out_pos_, out_len_ - out_pos_, MSG_NOSIGNAL);
    if (n > 0) {
      out_pos_ += static_cast<size_t>(n);
      continue;
    }
    if (n < 0 && errno == EINTR) continue;
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return;  // full; wait to drain
    dropClient();  // EPIPE, ECONNRESET: the client is gone
    return;
  }
  if (out_pos_ == out_len_) out_pos_ = out_len_ = 0;
}

}  // namespace robosim

#endif  // !ARDUINO && POSIX
