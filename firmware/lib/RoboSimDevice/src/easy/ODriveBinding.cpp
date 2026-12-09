// CAN buses and ODrive joints for the simple API (see ODriveBinding.h).
#include "Platform.h"

#if ROBOSIM_EASY_PLATFORM

#include <new>
#include <string.h>

#include "Backend.h"
#include "ODriveBinding.h"

#if ROBOSIM_EASY_ODRIVE
#include "../odrive/ODriveChannel.h"
#endif

#if ROBOSIM_EASY_PLATFORM == ROBOSIM_EASY_PLATFORM_NATIVE
#include "../sim/SimCanBus.h"
#include "../sim/SimODrive.h"
#elif ROBOSIM_EASY_ODRIVE
#include "../boards/esp32/can/Mcp2515CanBus.h"  // the class only with autowp-mcp2515
#include "../boards/esp32/can/TwaiCanBus.h"
#if defined(ROBOSIM_HAS_MCP2515)
#define ROBOSIM_EASY_MCP2515 1
#endif
#endif
#if !defined(ROBOSIM_EASY_MCP2515)
#define ROBOSIM_EASY_MCP2515 0
#endif

namespace robosim {
namespace easy {
namespace detail {

namespace {

#if !ROBOSIM_EASY_ODRIVE
const char* const kNoODrive =
    "ODrive needs the ODrive channel driver (odrive/ODriveChannel.h), not in this library";
#endif

#if ROBOSIM_EASY_ODRIVE
/// ODriveChannel, with its "current limit not set" refusal in the sketch's
/// words (the channel's own names board_config.h's kCurrentLimitA).
class EasyODriveChannel : public ODriveChannel {
 public:
  using ODriveChannel::ODriveChannel;
  const char* refusal() const override {
    static const char kNotSet[] = "current limit not set";
    const char* why = ODriveChannel::refusal();
    if (why != nullptr && strncmp(why, kNotSet, sizeof(kNotSet) - 1) == 0) {
      return "current limit not set: add .currentLimit(amps) to ODrive(), at most odrivetool's";
    }
    return why;
  }
};

/// The channel's settings from the sketch: the current limit (0 when the
/// sketch didn't give one: ENABLE is then refused). The gains stay the 0.5.x
/// defaults with gains_known false: the board doesn't know the drive's own
/// (odrivetool), so a SET_GAINS must name every value its frame carries.
ODriveChannel::Config odriveConfig(const ODrive& d) {
  ODriveChannel::Config c;
  c.current_limit = d.current_limit;
  return c;
}
#endif

#if ROBOSIM_EASY_PLATFORM == ROBOSIM_EASY_PLATFORM_NATIVE

/// The PC build: every CAN bus is a SimCanBus, whatever its pins.
class SimBusParts : public CanBusParts {
 public:
  ICanBus& bus() override { return bus_; }
  void beforeTick(float dt) override { bus_.advance(dt); }
  SimCanBus& sim() { return bus_; }

 private:
  SimCanBus bus_;
};
static_assert(sizeof(SimBusParts) <= sizes::kCanBusBytes, "kCanBusBytes too small");

#if ROBOSIM_EASY_ODRIVE
/// A SimODrive on the bus (it attaches itself) and the ODriveChannel that
/// drives it. As native_device's --odrive: a stiffer position loop than the
/// ODrive's default 20 (pos_gain 40: the hold after a stop settles inside the
/// conformance suite's windows) and a little friction; the channel holds the
/// same gains as the drive.
class SimODriveParts : public JointParts {
 public:
  SimODriveParts(SimBusParts& bus, const ODrive& d)
      : sim_(bus.sim(), d.node_id, driveConfig(), drivePlant()),
        channel_(bus.bus(), d.node_id, channelConfig(d)) {}
  IChannel& channel() override { return channel_; }
  ChannelInfo info() override {
    ChannelInfo i = channel_.channelInfo();
    addJointEncoderInfo(i);
    return i;
  }
  bool ready() override { return channel_.online(); }

 protected:
#if ROBOSIM_DUAL_ENCODER
  bool takesJointEncoder() override { return true; }
  void attachJointEncoder(IEncoder* encoder) override { channel_.setJointEncoder(encoder); }
  /// The joint encoder reads the simulated drive's motor angle (turns → rad).
  IEncoder* buildJointEncoder(EncoderBox& box, const EncoderSpec& e) override {
    return buildEncoder(box, e, &driveAngle, &sim_);
  }
  static float driveAngle(const void* drive) {
    return static_cast<const SimODrive*>(drive)->position() * kTwoPi;
  }
#endif

 private:
  static SimODrive::Config driveConfig() {
    SimODrive::Config c;
    c.pos_gain = 40.0f;
    return c;
  }
  static SimODrive::Plant drivePlant() {
    SimODrive::Plant p;
    p.friction = 2e-4f;
    return p;
  }
  static ODriveChannel::Config channelConfig(const ODrive& d) {
    const SimODrive::Config drive = driveConfig();
    ODriveChannel::Config c = odriveConfig(d);
    c.pos_gain = drive.pos_gain;
    c.vel_gain = drive.vel_gain;
    c.vel_integrator_gain = drive.vel_integrator_gain;
    c.gains_known = true;  // the simulated drive starts with exactly these
    return c;
  }

  SimODrive sim_;
  EasyODriveChannel channel_;
};
static_assert(sizeof(SimODriveParts) <= sizes::kJointBytes, "raise ROBOSIM_EASY_JOINT_BYTES");
#endif

#elif ROBOSIM_EASY_ODRIVE  // ESP32

// The CAN controllers of boards/esp32/can/ (ADR-0014). Mcp2515CanBus builds
// its MCP2515 object in begin(), so constructing it here touches no pins.
class TwaiParts : public CanBusParts {
 public:
  explicit TwaiParts(const CanBus& d) : bus_(d.pin1, d.pin2, d.bitrate) {}
  ICanBus& bus() override { return bus_; }

 private:
  esp32::TwaiCanBus bus_;
};
static_assert(sizeof(TwaiParts) <= sizes::kCanBusBytes, "kCanBusBytes too small");

#if ROBOSIM_EASY_MCP2515
class Mcp2515Parts : public CanBusParts {
 public:
  explicit Mcp2515Parts(const CanBus& d) : bus_(d.pin1, d.bitrate, d.crystal_hz) {}
  ICanBus& bus() override { return bus_; }

 private:
  esp32::Mcp2515CanBus bus_;
};
static_assert(sizeof(Mcp2515Parts) <= sizes::kCanBusBytes, "kCanBusBytes too small");
#endif

class ODriveParts : public JointParts {
 public:
  ODriveParts(ICanBus& bus, const ODrive& d) : channel_(bus, d.node_id, odriveConfig(d)) {}
  IChannel& channel() override { return channel_; }
  ChannelInfo info() override {
    ChannelInfo i = channel_.channelInfo();
    addJointEncoderInfo(i);
    return i;
  }
  bool ready() override { return channel_.online(); }

 protected:
#if ROBOSIM_DUAL_ENCODER
  bool takesJointEncoder() override { return true; }
  void attachJointEncoder(IEncoder* encoder) override { channel_.setJointEncoder(encoder); }
  IEncoder* buildJointEncoder(EncoderBox& box, const EncoderSpec& e) override {
    return buildEncoder(box, e, nullptr, nullptr);
  }
#endif

 private:
  EasyODriveChannel channel_;
};
static_assert(sizeof(ODriveParts) <= sizes::kJointBytes, "raise ROBOSIM_EASY_JOINT_BYTES");

#endif

}  // namespace

CanBusParts* buildCanBus(void* mem, const CanBus& d, const char** error) {
  if (d.bitrate == 0 || d.pin1 < 0 || (d.kind == CanBus::Kind::Twai && d.pin2 < 0) ||
      (d.kind == CanBus::Kind::Mcp2515 && d.crystal_hz == 0)) {
    *error = "CanBus: a pin, the bit rate or the crystal is missing";
    return nullptr;
  }
#if ROBOSIM_EASY_PLATFORM == ROBOSIM_EASY_PLATFORM_NATIVE
  SimBusParts* parts = new (mem) SimBusParts();
#elif ROBOSIM_EASY_ODRIVE
  CanBusParts* parts = nullptr;
  if (d.kind == CanBus::Kind::Twai) {
    parts = new (mem) TwaiParts(d);
  } else {
#if ROBOSIM_EASY_MCP2515
    parts = new (mem) Mcp2515Parts(d);
#else
    (void)mem;
    *error = "CanBus::mcp2515 needs the autowp-mcp2515 library (Library Manager: \"mcp2515\")";
    return nullptr;
#endif
  }
#endif
#if ROBOSIM_EASY_PLATFORM == ROBOSIM_EASY_PLATFORM_NATIVE || ROBOSIM_EASY_ODRIVE
  if (!parts->bus().begin()) {
    *error = "the CAN bus didn't start (pins, bit rate, crystal, wiring?)";
    parts->~CanBusParts();
    return nullptr;
  }
  return parts;
#else
  (void)mem;
  *error = kNoODrive;
  return nullptr;
#endif
}

JointParts* buildODrive(void* mem, CanBusParts& bus, const ODrive& driver, const char** error) {
  if (driver.node_id > 63) {
    *error = "ODrive: the CAN node id must be 0 to 63";
    return nullptr;
  }
  if (driver.current_limit_set &&
      (!(driver.current_limit > 0.0f) || driver.current_limit > 1000.0f)) {
    *error = "ODrive: currentLimit() must be a current above 0 A";
    return nullptr;
  }
#if ROBOSIM_EASY_ODRIVE && ROBOSIM_EASY_PLATFORM == ROBOSIM_EASY_PLATFORM_NATIVE
  return new (mem) SimODriveParts(static_cast<SimBusParts&>(bus), driver);
#elif ROBOSIM_EASY_ODRIVE
  return new (mem) ODriveParts(bus.bus(), driver);
#else
  (void)mem;
  (void)bus;
  *error = kNoODrive;
  return nullptr;
#endif
}

}  // namespace detail
}  // namespace easy
}  // namespace robosim

#endif  // ROBOSIM_EASY_PLATFORM
