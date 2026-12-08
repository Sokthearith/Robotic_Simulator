// CAN buses and ODrive joints for the simple API (see ODriveBinding.h).
#include "Platform.h"

#if ROBOSIM_EASY_PLATFORM

#include <new>

#include "Backend.h"
#include "ODriveBinding.h"

#if ROBOSIM_EASY_ODRIVE
#include "../odrive/ODriveChannel.h"
#endif

#if ROBOSIM_EASY_PLATFORM == ROBOSIM_EASY_PLATFORM_NATIVE
#include "../sim/SimCanBus.h"
#include "../sim/SimODrive.h"
#elif ROBOSIM_EASY_ODRIVE
#include "../boards/esp32/can/TwaiCanBus.h"
#if defined(__has_include)
#if __has_include(<mcp2515.h>)
#define ROBOSIM_EASY_MCP2515 1
#include "../boards/esp32/can/Mcp2515CanBus.h"
#endif
#endif
#endif
#if !defined(ROBOSIM_EASY_MCP2515)
#define ROBOSIM_EASY_MCP2515 0
#endif

namespace robosim {
namespace easy {
namespace detail {

namespace {

const char* const kNoODrive =
    "ODrive needs the ODrive channel driver (P5-T11), not in this library version yet";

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
/// A SimODrive on the bus and the ODriveChannel that drives it.
class SimODriveParts : public JointParts {
 public:
  // ASSUMED (P5-T11): ODriveChannel(ICanBus& bus, uint8_t node_id) and
  // ChannelInfo ODriveChannel::channelInfo() (ADR-0014's CAPABILITIES).
  SimODriveParts(SimBusParts& bus, uint8_t node)
      : sim_(bus.sim(), node), channel_(bus.bus(), node) {
    bus.sim().attach(&sim_);
  }
  IChannel& channel() override { return channel_; }
  ChannelInfo info() override { return channel_.channelInfo(); }

 private:
  SimODrive sim_;
  ODriveChannel channel_;
};
static_assert(sizeof(SimODriveParts) <= sizes::kJointBytes, "raise ROBOSIM_EASY_JOINT_BYTES");
#endif

#elif ROBOSIM_EASY_ODRIVE  // ESP32

// ASSUMED (P5-T11): esp32::TwaiCanBus(tx_pin, rx_pin, bitrate) and
// esp32::Mcp2515CanBus(cs_pin, bitrate, crystal_hz), both ICanBus.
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
  ODriveParts(ICanBus& bus, uint8_t node) : channel_(bus, node) {}
  IChannel& channel() override { return channel_; }
  ChannelInfo info() override { return channel_.channelInfo(); }

 private:
  ODriveChannel channel_;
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
#if ROBOSIM_EASY_ODRIVE && ROBOSIM_EASY_PLATFORM == ROBOSIM_EASY_PLATFORM_NATIVE
  return new (mem) SimODriveParts(static_cast<SimBusParts&>(bus), driver.node_id);
#elif ROBOSIM_EASY_ODRIVE
  return new (mem) ODriveParts(bus.bus(), driver.node_id);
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
