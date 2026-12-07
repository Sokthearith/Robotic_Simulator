// native_device: the RoboSimDevice library as a PC program on a pseudo-terminal
// (Phase 3, P3-T4). It is the firmware with simulated channels (SimAxis), so
// the backend, the UI and the device conformance tests can talk to the real
// device code without a board.
//
//     pio run -e native_device -d firmware
//     firmware/.pio/build/native_device/program [--channels N] [--watchdog-ms MS]
//
// Its command line matches FakeDevice's (python -m robotic_simulator.hardware.
// devices.fake --pty), so either can be used in its place:
// - the first line on stdout is the serial port to open (e.g. /dev/pts/7);
// - stdin takes the test hooks (see commands.h), one reply line each;
// - a banner goes to stderr;
// - stdin closing doesn't stop it; Ctrl-C (SIGINT) exits with 130, SIGTERM
//   ends it by that signal, as for the Python program.
//
// One thread: every 1 ms (from a monotonic clock) the plant steps and
// controlTick() runs, then poll(); between ticks it sleeps in select() on the
// pty and stdin, so a message is answered as soon as it arrives.
#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/select.h>
#include <unistd.h>

#include <string>

#include "RoboSimDevice.h"
#include "commands.h"
#include "posix_board.h"
#include "pty_transport.h"

using namespace native_device;

namespace {

constexpr const char* kDeviceName = "robosim-native";
constexpr const char* kBoardName = "native-pty";
constexpr const char* kFirmwareVersion = "0.1.0";  // lib/RoboSimDevice/library.json
constexpr uint64_t kTickUs = 1000;                  // the control rate: 1 kHz
constexpr float kTickS = 0.001f;
constexpr int kMaxCatchUpTicks = 1000;  // after a long stall, don't replay more than 1 s

volatile sig_atomic_t g_signal = 0;

void onSignal(int sig) { g_signal = sig; }

struct Options {
  long channels = 2;
  long watchdog_ms = 250;
};

const char* const kUsage =
    "usage: program --pty [--channels CHANNELS] [--watchdog-ms WATCHDOG_MS]\n";

/// A whole positive number, or false.
bool parseCount(const char* text, long* out) {
  if (text == nullptr || *text == '\0') return false;
  char* end = nullptr;
  errno = 0;
  const long v = strtol(text, &end, 10);
  if (errno != 0 || *end != '\0') return false;
  *out = v;
  return true;
}

/// FakeDevice's options: --pty (required), --channels N, --watchdog-ms MS.
/// Returns -1 to go on, else the exit code (0 after --help, 2 on a usage error).
int parseArgs(int argc, char** argv, Options* o) {
  bool pty = false;
  for (int i = 1; i < argc; ++i) {
    std::string arg = argv[i];
    std::string value;
    bool has_value = false;
    const size_t eq = arg.find('=');
    if (arg.rfind("--", 0) == 0 && eq != std::string::npos) {
      value = arg.substr(eq + 1);
      arg = arg.substr(0, eq);
      has_value = true;
    }
    if (arg == "-h" || arg == "--help") {
      fputs(kUsage, stdout);
      fputs(
          "\nRun the RoboSimDevice firmware (protocol v0) on a pseudo-terminal serial port.\n\n"
          "  --pty                      serve on a new pseudo-terminal; its path is the first\n"
          "                             line on stdout\n"
          "  --channels CHANNELS        number of channels, 1 to 7 (default 2)\n"
          "  --watchdog-ms WATCHDOG_MS  watchdog timeout (default 250)\n",
          stdout);
      return 0;
    }
    if (arg == "--pty" && !has_value) {
      pty = true;
      continue;
    }
    if (arg == "--channels" || arg == "--watchdog-ms") {
      if (!has_value) {
        if (i + 1 >= argc) {
          fprintf(stderr, "%serror: argument %s: expected one argument\n", kUsage, arg.c_str());
          return 2;
        }
        value = argv[++i];
      }
      long* target = arg == "--channels" ? &o->channels : &o->watchdog_ms;
      if (!parseCount(value.c_str(), target)) {
        fprintf(stderr, "%serror: argument %s: invalid int value: '%s'\n", kUsage, arg.c_str(),
                value.c_str());
        return 2;
      }
      continue;
    }
    fprintf(stderr, "%serror: unrecognized arguments: %s\n", kUsage, argv[i]);
    return 2;
  }
  if (!pty) {
    fprintf(stderr, "%serror: the following arguments are required: --pty\n", kUsage);
    return 2;
  }
  return -1;
}

/// Everything the loop runs.
struct Program {
  PosixBoard board;
  PtyTransport link;
  robosim::SimAxis axes[robosim::RoboSimDevice::kMaxChannels];
  robosim::RoboSimDevice device{kDeviceName, kBoardName, kFirmwareVersion};
  size_t channels = 0;
  uint64_t next_tick = 0;

  /// The control ticks that are due: the plant moves with the last output,
  /// then the channels run (SimAxis::tick, split so the device holds its lock).
  void tick() {
    const uint64_t now = board.micros();
    int n = 0;
    while (now >= next_tick) {
      for (size_t i = 0; i < channels; ++i) axes[i].motor.step(kTickS);
      device.controlTick(kTickS);
      next_tick += kTickUs;
      if (++n == kMaxCatchUpTicks) {
        next_tick = now + kTickUs;
        break;
      }
    }
  }

  void run() {
    device.poll();
    link.flush();
  }

  static void settle(void* self) { static_cast<Program*>(self)->run(); }
};

void reply(const std::string& line) {
  fputs(line.c_str(), stdout);
  fputc('\n', stdout);
  fflush(stdout);
}

}  // namespace

int main(int argc, char** argv) {
  Options options;
  const int code = parseArgs(argc, argv, &options);
  if (code >= 0) return code;

  static Program p;  // ~100 KB: not on the stack
  if (options.channels < 1 || options.watchdog_ms < 1 || options.watchdog_ms > 3600000) {
    fprintf(stderr, "error: --channels must be 1 or more and --watchdog-ms 1 .. 3600000\n");
    return 2;
  }
  for (long i = 0; i < options.channels; ++i) {
    if (!p.device.addChannel(p.axes[i].channel)) {
      fprintf(stderr,
              "error: %ld channels: STATUS or TELEMETRY wouldn't fit one protocol line "
              "(at most %ld)\n",
              options.channels, i);
      return 2;
    }
  }
  p.channels = static_cast<size_t>(options.channels);
  p.device.setWatchdogMs(static_cast<uint32_t>(options.watchdog_ms));

  std::string error;
  if (!p.link.open(&error)) {
    fprintf(stderr, "error: can't set up a pseudo-terminal: %s\n", error.c_str());
    return 1;
  }

  struct sigaction sa;
  memset(&sa, 0, sizeof(sa));
  sa.sa_handler = onSignal;
  sigemptyset(&sa.sa_mask);
  sigaction(SIGINT, &sa, nullptr);
  sigaction(SIGTERM, &sa, nullptr);
  signal(SIGPIPE, SIG_IGN);  // a closed stdout must not kill the device

  p.device.begin(p.link, p.board);
  p.next_tick = p.board.micros() + kTickUs;

  reply(p.link.port());
  fprintf(stderr,
          "RoboSimDevice native_device (%ld channels) on %s. Open that port; Ctrl-C to stop.\n"
          "Test hooks on stdin, %s\n",
          options.channels, p.link.port().c_str(), kCommandsHelp);
  fflush(stderr);

  Hooks hooks{p.device, p.board, p.axes, &Program::settle, &p};
  bool stdin_open = true;
  std::string pending;  // a stdin line being read

  while (g_signal == 0) {
    p.tick();
    p.run();

    // Sleep until the next tick, or until the host or stdin has something.
    fd_set readable;
    fd_set writable;
    FD_ZERO(&readable);
    FD_ZERO(&writable);
    FD_SET(p.link.fd(), &readable);
    if (p.link.pending()) FD_SET(p.link.fd(), &writable);
    int top = p.link.fd();
    if (stdin_open) {
      FD_SET(STDIN_FILENO, &readable);
      if (STDIN_FILENO > top) top = STDIN_FILENO;
    }
    const uint64_t now = p.board.micros();
    const uint64_t wait_us = p.next_tick > now ? p.next_tick - now : 0;
    struct timespec timeout;
    timeout.tv_sec = static_cast<time_t>(wait_us / 1000000u);
    timeout.tv_nsec = static_cast<long>((wait_us % 1000000u) * 1000u);
    const int ready = pselect(top + 1, &readable, &writable, nullptr, &timeout, nullptr);
    if (ready <= 0 || !stdin_open || !FD_ISSET(STDIN_FILENO, &readable)) continue;

    char buf[512];
    const ssize_t n = read(STDIN_FILENO, buf, sizeof(buf));
    if (n < 0 && (errno == EINTR || errno == EAGAIN)) continue;
    if (n <= 0) {  // end of stdin: the last line, then keep serving (FakeDevice does)
      stdin_open = false;
      buf[0] = '\n';
    }
    pending.append(buf, n > 0 ? static_cast<size_t>(n) : 1u);
    for (size_t nl; (nl = pending.find('\n')) != std::string::npos;) {
      const std::string line = pending.substr(0, nl + 1);
      pending.erase(0, nl + 1);
      p.tick();  // the hooks see the device as of now
      std::string out;
      if (runCommand(hooks, line, &out)) reply(out);
    }
  }

  const int sig = g_signal;
  p.link.close();
  if (sig == SIGINT) return 130;  // as Python's KeyboardInterrupt in FakeDevice's main()
  signal(sig, SIG_DFL);           // anything else: end by the signal, as Python does
  raise(sig);
  return 128 + sig;
}
