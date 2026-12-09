// native_device: the RoboSimDevice library as a PC program on a pseudo-terminal
// or on TCP (Phase 3, P3-T4; TCP in Phase 4, P4-T4). It is the firmware with
// simulated channels (SimAxis), so the backend, the UI and the device
// conformance tests can talk to the real device code without a board.
//
//     pio run -e native_device -d firmware
//     firmware/.pio/build/native_device/program --pty [--channels N] [--watchdog-ms MS]
//     firmware/.pio/build/native_device/program --tcp [HOST:]PORT [...]
//     firmware/.pio/build/native_device/program --pty --odrive N [...]
//
// --odrive N (P5-T11, ADR-0014): the first N channels are ODriveChannels on
// one simulated CAN bus (SimCanBus, 250 kbit/s) with a simulated ODrive each
// (SimODrive, node ids 2, 3, …); the other channels stay SimAxis. The same
// conformance checks then run against the ODrive channel's code.
//
// Phase 7 (phase7.h). Without these flags the device is exactly as before.
// --phase7: features set_zero, get_gains, test_move (pid_tuning and
//   dual_encoder are added by the device); every SimAxis channel has live
//   gains, a joint encoder (a second SimEncoder on its shaft: encoder2
//   quadrature / as5047_spi / as5600, telemetry pos2).
// --servo CH (repeatable): channel CH is an RC servo (rc_servo, commanded).
// --encoder-only CH (repeatable): channel CH has no motor (none).
// Either of the last two implies --phase7. The stdin hook `turn <ch> <rad>`
// turns a disabled channel's shaft by hand.
//
// Its command line matches FakeDevice's (python -m robotic_simulator.hardware.
// devices.fake --pty | --tcp [HOST:]PORT), so either can be used in its place:
// - the first line on stdout is the serial port to open (e.g. /dev/pts/7), or
//   with --tcp the address to connect to (e.g. 127.0.0.1:5757; HOST defaults
//   to 127.0.0.1, PORT 0 picks a free one). Over TCP it serves one client at a
//   time, like a Wi-Fi board (transport/PosixTcpTransport.h, ADR-0010);
// - stdin takes the test hooks (see commands.h), one reply line each;
// - a banner goes to stderr;
// - stdin closing doesn't stop it; Ctrl-C (SIGINT) exits with 130, SIGTERM
//   ends it by that signal, as for the Python program.
//
// One thread: every 1 ms (from a monotonic clock) the plant steps and
// controlTick() runs, then poll(); between ticks it sleeps in select() on the
// link (the pty, or the TCP sockets) and stdin, so a message is answered as
// soon as it arrives.
#include <errno.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/select.h>
#include <unistd.h>

#include <memory>
#include <string>
#include <vector>

#include "RoboSimDevice.h"
#include "odrive/ODriveChannel.h"
#include "sim/SimCanBus.h"
#include "sim/SimODrive.h"
#include "commands.h"
#include "phase7.h"
#include "posix_board.h"
#include "pty_transport.h"
#include "transport/PosixTcpTransport.h"

using namespace native_device;

namespace {

constexpr const char* kDeviceName = "robosim-native";
constexpr const char* kBoardName = "native-pty";
constexpr const char* kFirmwareVersion = "0.1.0";  // lib/RoboSimDevice/library.json
constexpr uint64_t kTickUs = 1000;                  // the control rate: 1 kHz
constexpr float kTickS = 0.001f;
constexpr int kMaxCatchUpTicks = 1000;  // after a long stall, don't replay more than 1 s
constexpr uint8_t kFirstNodeId = 2;     // the owner's bench: --odrive's first drive

// --odrive's drives. A stiffer position loop than the ODrive's default 20
// (pos_gain 40: the hold after a stop settles in about 0.15 s, inside the
// conformance suite's windows) and a little friction. The channel must hold
// the same gains as the drive (it reports and changes the ODrive's own).
robosim::SimODrive::Config simDriveConfig() {
  robosim::SimODrive::Config c;
  c.pos_gain = 40.0f;
  return c;
}
robosim::SimODrive::Plant simDrivePlant() {
  robosim::SimODrive::Plant p;
  p.friction = 2e-4f;
  return p;
}
robosim::ODriveChannel::Config simChannelConfig() {
  robosim::ODriveChannel::Config c;
  c.pos_gain = simDriveConfig().pos_gain;
  c.vel_gain = simDriveConfig().vel_gain;
  c.vel_integrator_gain = simDriveConfig().vel_integrator_gain;
  c.gains_known = true;  // the simulated drive starts with exactly these
  c.current_limit = simDriveConfig().current_lim;  // as a board sets kCurrentLimitA
  return c;
}

volatile sig_atomic_t g_signal = 0;

void onSignal(int sig) { g_signal = sig; }

struct Options {
  bool tcp = false;  // else --pty
  std::string host = "127.0.0.1";
  long port = 0;
  long channels = -1;  // not given: 2, or --odrive's N if larger
  long watchdog_ms = 250;
  long odrive = 0;
  bool phase7 = false;
  std::vector<long> servo;         // --servo CH
  std::vector<long> encoder_only;  // --encoder-only CH
};

const char* const kUsage =
    "usage: program (--pty | --tcp [HOST:]PORT) [--channels CHANNELS] "
    "[--watchdog-ms WATCHDOG_MS] [--odrive N] [--phase7] [--servo CH] [--encoder-only CH]\n";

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

/// `[HOST:]PORT` as FakeDevice's _tcp_address() reads it: the last ':' splits
/// them, an IPv6 host goes in brackets ([::1]:5757), no HOST is 127.0.0.1.
bool parseTcpAddress(const std::string& text, Options* o) {
  const size_t colon = text.rfind(':');
  std::string host = colon == std::string::npos ? "" : text.substr(0, colon);
  const std::string port = colon == std::string::npos ? text : text.substr(colon + 1);
  if (!host.empty() && host.front() == '[') host.erase(0, 1);
  if (!host.empty() && host.back() == ']') host.pop_back();
  const bool digits = port.find_first_not_of("0123456789") == std::string::npos;
  if (port.empty() || port.size() > 5 || !digits) return false;
  const long value = strtol(port.c_str(), nullptr, 10);
  if (value > 65535) return false;
  o->host = host.empty() ? "127.0.0.1" : host;
  o->port = value;
  return true;
}

/// FakeDevice's options: --pty or --tcp [HOST:]PORT (one of them), --channels N,
/// --watchdog-ms MS. Returns -1 to go on, else the exit code (0 after --help,
/// 2 on a usage error).
int parseArgs(int argc, char** argv, Options* o) {
  bool pty = false;
  bool tcp = false;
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
          "\nRun the RoboSimDevice firmware (protocol v0) on a pseudo-terminal serial port,\n"
          "or on TCP.\n\n"
          "  --pty                      serve on a new pseudo-terminal; its path is the first\n"
          "                             line on stdout\n"
          "  --tcp [HOST:]PORT          listen on TCP like a Wi-Fi board, one client at a time;\n"
          "                             HOST defaults to 127.0.0.1, PORT 0 picks a free one (a\n"
          "                             board uses 5757). The address is the first line on stdout\n"
          "  --channels CHANNELS        number of channels, 1 to 7 (default 2)\n"
          "  --watchdog-ms WATCHDOG_MS  watchdog timeout (default 250)\n"
          "  --odrive N                 the first N channels are ODrive channels on a\n"
          "                             simulated CAN bus, simulated ODrives at node ids 2..\n"
          "  --phase7                   Phase 7: get_gains, test_move, joint encoders (pos2)\n"
          "  --servo CH                 channel CH is an RC servo (implies --phase7; repeatable)\n"
          "  --encoder-only CH          channel CH has no motor (implies --phase7; repeatable)\n",
          stdout);
      return 0;
    }
    if (arg == "--pty" && !has_value) {
      if (tcp) {
        fprintf(stderr, "%serror: argument --pty: not allowed with argument --tcp\n", kUsage);
        return 2;
      }
      pty = true;
      continue;
    }
    if (arg == "--tcp") {
      if (pty) {
        fprintf(stderr, "%serror: argument --tcp: not allowed with argument --pty\n", kUsage);
        return 2;
      }
      if (!has_value) {
        if (i + 1 >= argc) {
          fprintf(stderr, "%serror: argument --tcp: expected one argument\n", kUsage);
          return 2;
        }
        value = argv[++i];
      }
      if (!parseTcpAddress(value, o)) {
        fprintf(stderr,
                "%serror: argument --tcp: expected [HOST:]PORT with PORT 0-65535, got '%s'\n",
                kUsage, value.c_str());
        return 2;
      }
      tcp = true;
      continue;
    }
    if (arg == "--phase7" && !has_value) {
      o->phase7 = true;
      continue;
    }
    if (arg == "--servo" || arg == "--encoder-only") {
      if (!has_value) {
        if (i + 1 >= argc) {
          fprintf(stderr, "%serror: argument %s: expected one argument\n", kUsage, arg.c_str());
          return 2;
        }
        value = argv[++i];
      }
      long ch = 0;
      if (!parseCount(value.c_str(), &ch)) {
        fprintf(stderr, "%serror: argument %s: invalid int value: '%s'\n", kUsage, arg.c_str(),
                value.c_str());
        return 2;
      }
      (arg == "--servo" ? o->servo : o->encoder_only).push_back(ch);
      o->phase7 = true;
      continue;
    }
    if (arg == "--channels" || arg == "--watchdog-ms" || arg == "--odrive") {
      if (!has_value) {
        if (i + 1 >= argc) {
          fprintf(stderr, "%serror: argument %s: expected one argument\n", kUsage, arg.c_str());
          return 2;
        }
        value = argv[++i];
      }
      long* target = arg == "--channels"   ? &o->channels
                     : arg == "--odrive" ? &o->odrive
                                         : &o->watchdog_ms;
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
  if (!pty && !tcp) {
    fprintf(stderr, "%serror: one of the arguments --pty --tcp is required\n", kUsage);
    return 2;
  }
  o->tcp = tcp;
  return -1;
}

/// Everything the loop runs.
struct Program {
  PosixBoard board;
  PtyTransport pty;
  robosim::PosixTcpTransport tcp;
  bool use_tcp = false;
  robosim::SimAxis axes[robosim::RoboSimDevice::kMaxChannels];
  robosim::RoboSimDevice device{kDeviceName, kBoardName, kFirmwareVersion};
  size_t channels = 0;
  // --odrive: channels 0 .. odrives-1.
  robosim::SimCanBus can;
  robosim::ODriveBus odrive_bus{can};
  std::unique_ptr<robosim::SimODrive> drives[robosim::RoboSimDevice::kMaxChannels];
  std::unique_ptr<robosim::ODriveChannel> odrive_channels[robosim::RoboSimDevice::kMaxChannels];
  size_t odrives = 0;
  // Phase 7 (phase7.h): a joint encoder per SimAxis, servo and encoder-only channels.
  std::unique_ptr<robosim::SimEncoder> joint_encoders[robosim::RoboSimDevice::kMaxChannels];
  std::unique_ptr<ServoAxis> servos[robosim::RoboSimDevice::kMaxChannels];
  std::unique_ptr<EncoderOnlyAxis> encoder_only[robosim::RoboSimDevice::kMaxChannels];
  uint64_t next_tick = 0;

  /// The control ticks that are due: the plant moves with the last output,
  /// then the channels run (SimAxis::tick, split so the device holds its lock).
  void tick() {
    const uint64_t now = board.micros();
    int n = 0;
    while (now >= next_tick) {
      for (size_t i = odrives; i < channels; ++i) axes[i].motor.step(kTickS);  // (unused by
      // a servo or an encoder-only channel: their parts have no physics to step)
      if (odrives > 0) can.advance(kTickS);  // frames delivered, the drives step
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
    if (use_tcp) {
      tcp.flush();
    } else {
      pty.flush();
    }
  }

  /// The link's descriptors to wait on; returns the highest.
  int addTo(fd_set* readable, fd_set* writable) const {
    if (use_tcp) return tcp.addTo(readable, writable, -1);
    FD_SET(pty.fd(), readable);
    if (pty.pending()) FD_SET(pty.fd(), writable);
    return pty.fd();
  }

  robosim::ITransport& link() {
    if (use_tcp) return tcp;
    return pty;
  }

  void close() {
    pty.close();
    tcp.close();
  }

  static void settle(void* self) { static_cast<Program*>(self)->run(); }

  static void block(void* self, size_t ch, bool on) {
    Program& p = *static_cast<Program*>(self);
    if (ch < p.odrives) {
      p.drives[ch]->setBlocked(on);
    } else {
      p.axes[ch].motor.setBlocked(on);
    }
  }

  /// The `turn` hook: a disabled channel's shaft turned by hand.
  static bool turn(void* self, size_t ch, double rad, std::string* error) {
    Program& p = *static_cast<Program*>(self);
    if (p.device.channel(ch).state().enabled) {
      *error = "error: channel " + std::to_string(ch) + " is enabled: disable it first";
      return false;
    }
    if (ch < p.odrives || p.servos[ch]) {
      *error = "error: channel " + std::to_string(ch) + " can't be turned by hand here";
      return false;
    }
    robosim::SimMotor& shaft = p.encoder_only[ch] ? p.encoder_only[ch]->shaft : p.axes[ch].motor;
    shaft.setPosition(shaft.position() + static_cast<float>(rad));
    return true;
  }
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

  static Program p;  // ~500 KB (the CAN log): not on the stack
  if (options.channels < 0) options.channels = options.odrive > 2 ? options.odrive : 2;
  if (options.channels < 1 || options.watchdog_ms < 1 || options.watchdog_ms > 3600000) {
    fprintf(stderr, "error: --channels must be 1 or more and --watchdog-ms 1 .. 3600000\n");
    return 2;
  }
  const long max_odrives = static_cast<long>(robosim::ODriveBus::kMaxAxes);
  if (options.odrive < 0 || options.odrive > max_odrives || options.odrive > options.channels) {
    fprintf(stderr, "error: --odrive must be 0 .. %ld and at most --channels (%ld)\n",
            max_odrives, options.channels);
    return 2;
  }
  if (options.odrive > 0) p.can.begin();
  for (long i = 0; i < options.odrive; ++i) {
    const uint8_t node = static_cast<uint8_t>(kFirstNodeId + i);
    p.drives[i].reset(new robosim::SimODrive(p.can, node, simDriveConfig(), simDrivePlant()));
    p.odrive_channels[i].reset(new robosim::ODriveChannel(p.odrive_bus, node, simChannelConfig()));
  }
  p.odrives = static_cast<size_t>(options.odrive);
  for (const long ch : options.servo) {
    if (ch < options.odrive || ch >= options.channels) {
      fprintf(stderr, "error: --servo %ld: no such SimAxis channel\n", ch);
      return 2;
    }
    p.servos[ch].reset(new ServoAxis());
  }
  for (const long ch : options.encoder_only) {
    if (ch < options.odrive || ch >= options.channels || p.servos[ch]) {
      fprintf(stderr, "error: --encoder-only %ld: no such SimAxis channel (or a servo)\n", ch);
      return 2;
    }
    p.encoder_only[ch].reset(new EncoderOnlyAxis());
  }
  // Phase 7 channel descriptions (CAPABILITIES).
  static const char* const kFeatures7[] = {"set_zero", "get_gains", "test_move"};
  static const char* const kJointEncoders[] = {"quadrature", "as5047_spi", "as5600"};
  static const robosim::protocol::TelemetryField kTelemetry7[] = {
      robosim::protocol::TelemetryField::Pos, robosim::protocol::TelemetryField::Vel,
      robosim::protocol::TelemetryField::Cur, robosim::protocol::TelemetryField::Err,
      robosim::protocol::TelemetryField::Out, robosim::protocol::TelemetryField::Pos2};
  static const char* const kServoMotor[] = {"rc_servo"};
  static const char* const kServoEncoder[] = {"commanded"};
  static const char* const kPositionOnly[] = {"position"};
  static const char* const kNoMotor[] = {"none"};
  if (options.phase7) p.device.setFeatures({kFeatures7, 3});
  for (long i = 0; i < options.channels; ++i) {
    bool added;
    if (i < options.odrive) {
      added = p.device.addChannel(*p.odrive_channels[i], p.odrive_channels[i]->channelInfo());
    } else if (p.servos[i]) {
      robosim::ChannelInfo info = robosim::ChannelInfo::defaults();
      info.motor = {kServoMotor, 1};
      info.encoder = {kServoEncoder, 1};
      info.control = {kPositionOnly, 1};
      info.settings = &p.servos[i]->settings;
      added = p.device.addChannel(p.servos[i]->channel, info);
    } else if (p.encoder_only[i]) {
      robosim::ChannelInfo info = robosim::ChannelInfo::defaults();
      info.motor = {kNoMotor, 1};
      info.control = {nullptr, 0};
      added = p.device.addChannel(p.encoder_only[i]->channel, info);
    } else if (options.phase7) {
      p.joint_encoders[i].reset(new robosim::SimEncoder(p.axes[i].motor));
      p.axes[i].channel.setJointEncoder(p.joint_encoders[i].get());
      robosim::ChannelInfo info = robosim::ChannelInfo::pidDefaults();
      info.telemetry = kTelemetry7;
      info.telemetry_count = 6;
      info.encoder2 = {kJointEncoders, 3};
      added = p.device.addChannel(p.axes[i].channel, info);
    } else {
      added = p.device.addChannel(p.axes[i].channel);
    }
    if (!added) {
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
  p.use_tcp = options.tcp;
  if (p.use_tcp) {
    if (!p.tcp.listen(options.host.c_str(), static_cast<uint16_t>(options.port), &error)) {
      // FakeDevice's wording (serve_tcp), so a test can treat either program alike
      const bool v6 = options.host.find(':') != std::string::npos;
      fprintf(stderr, "error: Can't listen on %s%s%s:%ld: %s\n", v6 ? "[" : "",
              options.host.c_str(), v6 ? "]" : "", options.port, error.c_str());
      return 1;
    }
  } else if (!p.pty.open(&error)) {
    fprintf(stderr, "error: can't set up a pseudo-terminal: %s\n", error.c_str());
    return 1;
  }
  const std::string where = p.use_tcp ? p.tcp.address() : p.pty.port();
  const char* const hint =
      p.use_tcp ? "Connect to that address (one client at a time)" : "Open that port";

  struct sigaction sa;
  memset(&sa, 0, sizeof(sa));
  sa.sa_handler = onSignal;
  sigemptyset(&sa.sa_mask);
  sigaction(SIGINT, &sa, nullptr);
  sigaction(SIGTERM, &sa, nullptr);
  signal(SIGPIPE, SIG_IGN);  // a closed stdout must not kill the device

  p.device.begin(p.link(), p.board);
  p.next_tick = p.board.micros() + kTickUs;
  if (p.odrives > 0) {
    // As the ESP32 app: the simulated ODrives' first heartbeats arrive
    // before the host can connect (ENABLE needs one). They send at once.
    const uint64_t until = p.board.micros() + 5 * kTickUs;
    while (p.board.micros() < until) p.tick();
  }

  reply(where);
  fprintf(stderr,
          "RoboSimDevice native_device (%ld channels, %ld ODrive) on %s. %s; Ctrl-C to stop.\n"
          "Test hooks on stdin, %s\n",
          options.channels, options.odrive, where.c_str(), hint, kCommandsHelp);
  fflush(stderr);

  Hooks hooks{p.device, p.board, p.axes, &Program::block, &Program::settle, &p, &Program::turn};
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
    int top = p.addTo(&readable, &writable);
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
  p.close();
  if (sig == SIGINT) return 130;  // as Python's KeyboardInterrupt in FakeDevice's main()
  signal(sig, SIG_DFL);           // anything else: end by the signal, as Python does
  raise(sig);
  return 128 + sig;
}
