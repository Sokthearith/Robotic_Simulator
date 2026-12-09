// The stdin test hooks, with exactly FakeDevice's syntax and replies
// (run_command() in backend/.../hardware/devices/fake.py), so a test or the
// browser e2e can drive either program the same way:
//
//     fault FOLLOWING_ERROR 0     (or ENCODER, LIMIT, OVERCURRENT, …; "all" for every channel)
//     estop on                    (estop off releases it; the host still has to CLEAR_FAULT)
//     stall 1                     (stall 1 off)
//     status
//     help
//     turn 1 0.5                  (Phase 7: turn a disabled channel's shaft by hand, rad;
//                                  not in the help text, which stays FakeDevice's)
//
// Every non-empty line gets one reply line: "ok …" or "error: …".
#pragma once

#include <stddef.h>

#include <string>

#include "RoboSimDevice.h"
#include "posix_board.h"

namespace native_device {

/// FakeDevice's COMMANDS_HELP, byte for byte.
extern const char* const kCommandsHelp;

/// What the hooks act on.
struct Hooks {
  robosim::RoboSimDevice& device;
  PosixBoard& board;
  robosim::SimAxis* axes;  ///< device.channelCount() of them
  /// "stall": blocks or frees channel `ch`'s motor (a SimAxis's, or a
  /// simulated ODrive's with --odrive).
  void (*block)(void* context, size_t ch, bool on);
  /// Runs the device once (poll() and a flush), so what a hook changed is on
  /// the wire before its "ok" is printed, as with FakeDevice.
  void (*settle)(void* context);
  void* context;
  /// "turn": moves a disabled channel's shaft by `rad` (false + error: refused).
  bool (*turn)(void* context, size_t ch, double rad, std::string* error) = nullptr;
};

/// Run one command line. Returns false for an empty line (no reply), else
/// true with the reply line (no newline) in `reply`.
bool runCommand(Hooks& hooks, const std::string& line, std::string* reply);

}  // namespace native_device
