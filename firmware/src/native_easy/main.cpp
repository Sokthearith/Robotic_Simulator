// native_easy: the simple Arduino API's 01_ODriveCAN example sketch as a PC
// program (P5-T12, ADR-0015), so the device conformance suite can run against
// the very sketch the owner flashes. The sketch's CanBus is a SimCanBus with a
// SimODrive on it (easy/ODriveBinding.cpp); everything else is the sketch,
// unchanged.
//
//     pio run -e native_easy -d firmware
//     firmware/.pio/build/native_easy/program --pty            # first stdout line: the port
//     firmware/.pio/build/native_easy/program --tcp [HOST:]PORT  # first line: the address
//
// It is a board, not a test rig: one channel (the sketch's), no stdin test
// hooks, no --channels or --watchdog-ms. Connect to it as to a board:
// `robotic-simulator conformance --serial /dev/pts/N` or `--tcp HOST:PORT`
// (backend/tests/test_firmware_easy.py).
//
// The link is native_device's PtyTransport (compiled in by this env's
// build_src_filter) or the library's PosixTcpTransport. One thread: the
// sketch's loop() (robot.update(), which also runs the 1 kHz control ticks
// from the monotonic clock), then the link is flushed, then it sleeps in
// select() until the next tick or until the host sends something.
#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/select.h>
#include <time.h>

#include <string>

#include <RoboSim.h>

#include "../native_device/pty_transport.h"
#include "transport/PosixTcpTransport.h"

// The sketch: setup(), loop() and its globals, as the Arduino IDE builds them.
#include "../../lib/RoboSimDevice/examples/01_ODriveCAN/01_ODriveCAN.ino"

namespace {

constexpr long kTickNs = 1000000;  // wake at least every 1 ms: the control rate

volatile sig_atomic_t g_signal = 0;

void onSignal(int sig) { g_signal = sig; }

const char* const kUsage = "usage: program (--pty | --tcp [HOST:]PORT)\n";

/// `[HOST:]PORT`, as native_device reads it: no HOST is 127.0.0.1, an IPv6
/// host goes in brackets.
bool parseTcpAddress(const std::string& text, std::string* host, long* port) {
  const size_t colon = text.rfind(':');
  std::string h = colon == std::string::npos ? "" : text.substr(0, colon);
  const std::string p = colon == std::string::npos ? text : text.substr(colon + 1);
  if (!h.empty() && h.front() == '[') h.erase(0, 1);
  if (!h.empty() && h.back() == ']') h.pop_back();
  if (p.empty() || p.size() > 5 || p.find_first_not_of("0123456789") != std::string::npos) {
    return false;
  }
  const long value = strtol(p.c_str(), nullptr, 10);
  if (value > 65535) return false;
  *host = h.empty() ? "127.0.0.1" : h;
  *port = value;
  return true;
}

}  // namespace

int main(int argc, char** argv) {
  bool tcp = false;
  std::string host;
  long port = 0;
  if (argc == 2 && strcmp(argv[1], "--pty") == 0) {
    tcp = false;
  } else if (argc == 3 && strcmp(argv[1], "--tcp") == 0 &&
             parseTcpAddress(argv[2], &host, &port)) {
    tcp = true;
  } else {
    fputs(kUsage, argc == 2 && strcmp(argv[1], "--help") == 0 ? stdout : stderr);
    return argc == 2 && strcmp(argv[1], "--help") == 0 ? 0 : 2;
  }

  static native_device::PtyTransport pty;
  static robosim::PosixTcpTransport tcp_link;
  std::string error;
  if (tcp) {
    if (!tcp_link.listen(host.c_str(), static_cast<uint16_t>(port), &error)) {
      fprintf(stderr, "error: Can't listen on %s:%ld: %s\n", host.c_str(), port, error.c_str());
      return 1;
    }
  } else if (!pty.open(&error)) {
    fprintf(stderr, "error: can't set up a pseudo-terminal: %s\n", error.c_str());
    return 1;
  }
  robosim::ITransport& link = tcp ? static_cast<robosim::ITransport&>(tcp_link) : pty;

  struct sigaction sa;
  memset(&sa, 0, sizeof(sa));
  sa.sa_handler = onSignal;
  sigemptyset(&sa.sa_mask);
  sigaction(SIGINT, &sa, nullptr);
  sigaction(SIGTERM, &sa, nullptr);
  signal(SIGPIPE, SIG_IGN);

  robot.setNativeLink(link);  // the sketch's robot.begin() takes it as its Serial
  setup();

  const std::string where = tcp ? tcp_link.address() : pty.port();
  printf("%s\n", where.c_str());
  fflush(stdout);
  fprintf(stderr,
          "RoboSim.h sketch 01_ODriveCAN (simulated ODrive, node 2) on %s; Ctrl-C to stop.\n",
          where.c_str());
  if (!robot.ok()) {
    fprintf(stderr, "not started: %s\n", robot.error());
  }

  while (g_signal == 0) {
    loop();
    if (tcp) {
      tcp_link.flush();
    } else {
      pty.flush();
    }

    fd_set readable;
    fd_set writable;
    FD_ZERO(&readable);
    FD_ZERO(&writable);
    int top;
    if (tcp) {
      top = tcp_link.addTo(&readable, &writable, -1);
    } else {
      FD_SET(pty.fd(), &readable);
      if (pty.pending()) FD_SET(pty.fd(), &writable);
      top = pty.fd();
    }
    struct timespec timeout = {0, kTickNs};
    const int ready = pselect(top + 1, &readable, &writable, nullptr, &timeout, nullptr);
    if (ready < 0 && errno != EINTR) {
      perror("select");
      break;
    }
  }

  const int sig = g_signal;
  pty.close();
  tcp_link.close();
  if (sig == 0) return 1;  // select() failed
  if (sig == SIGINT) return 130;
  signal(sig, SIG_DFL);  // anything else: end by the signal
  raise(sig);
  return 128 + sig;
}
