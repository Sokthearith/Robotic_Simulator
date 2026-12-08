// Which boards the simple API runs on, and what each one brings (ADR-0015).
//
//   ROBOSIM_EASY_PLATFORM_ESP32   an ESP32 with the Arduino core: StepDir and
//                                 Quadrature on the ESP32 port (hardware timer,
//                                 PCNT), PwmHBridge on the Arduino port, the
//                                 1 kHz control task of Esp32Board
//   ROBOSIM_EASY_PLATFORM_NATIVE  the PC build (tests): every driver is
//                                 simulated (SimMotor, SimEncoder; SimODrive
//                                 on a SimCanBus), the control ticks run
//                                 inside robot.update()
//
// On any other board ROBOSIM_EASY_PLATFORM is 0: the easy/ sources compile to
// nothing (the library is still built for AVR, STM32 and RP2040), and
// RoboSim.h stops the build with a message. Those ports keep the full
// RoboSimDevice API (HARDWARE_ABSTRACTION.md §6).
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "../config.h"

#define ROBOSIM_EASY_PLATFORM_ESP32 1
#define ROBOSIM_EASY_PLATFORM_NATIVE 2

#if defined(ESP_PLATFORM) && defined(ARDUINO)
#define ROBOSIM_EASY_PLATFORM ROBOSIM_EASY_PLATFORM_ESP32
#elif !defined(ARDUINO) && !defined(ESP_PLATFORM)
#define ROBOSIM_EASY_PLATFORM ROBOSIM_EASY_PLATFORM_NATIVE
#else
#define ROBOSIM_EASY_PLATFORM 0
#endif

/// Bytes reserved per joint for its driver objects (motor, encoder, channel).
/// The platform's sources check with a static_assert that every kind fits.
#ifndef ROBOSIM_EASY_JOINT_BYTES
#define ROBOSIM_EASY_JOINT_BYTES 1024
#endif

/// CAN buses one robot can have (each ODrive names its bus; equal
/// descriptions share one). The ESP32 has one TWAI controller.
#ifndef ROBOSIM_EASY_MAX_CAN_BUSES
#define ROBOSIM_EASY_MAX_CAN_BUSES 1
#endif

#if ROBOSIM_EASY_PLATFORM == ROBOSIM_EASY_PLATFORM_ESP32
#include "../boards/esp32/Esp32Board.h"
#elif ROBOSIM_EASY_PLATFORM == ROBOSIM_EASY_PLATFORM_NATIVE
#include <time.h>

#include "../device/IBoard.h"
#include "../sim/SimCanBus.h"
#endif

namespace robosim {
namespace easy {

namespace sizes {
constexpr size_t kMaxJoints = robosim::config::kMaxChannels;
constexpr size_t kJointBytes = ROBOSIM_EASY_JOINT_BYTES;
constexpr size_t kMaxCanBuses = ROBOSIM_EASY_MAX_CAN_BUSES;
/// Bytes reserved per CAN bus. The PC build's SimCanBus keeps a frame log
/// (~400 KB); a board's bus driver is small: Mcp2515CanBus, the larger, is
/// mostly its 32-frame transmit queue (CanTxFifo).
#if ROBOSIM_EASY_PLATFORM == ROBOSIM_EASY_PLATFORM_NATIVE
constexpr size_t kCanBusBytes = sizeof(SimCanBus) + 64;
#else
constexpr size_t kCanBusBytes = 1024;
#endif
static_assert(kMaxCanBuses >= 1 && kMaxCanBuses <= 4, "ROBOSIM_EASY_MAX_CAN_BUSES must be 1 to 4");
}  // namespace sizes

namespace detail {

#if ROBOSIM_EASY_PLATFORM == ROBOSIM_EASY_PLATFORM_ESP32
/// The board the robot builds for itself.
using BuiltinBoard = esp32::Esp32Board;
using BuiltinBoardConfig = esp32::Esp32BoardConfig;
constexpr const char* kBoardName = "esp32";
#elif ROBOSIM_EASY_PLATFORM == ROBOSIM_EASY_PLATFORM_NATIVE
struct BuiltinBoardConfig {
  int estop_pin = -1;
  bool estop_active_high = true;
};
/// The PC build's board: a monotonic clock, no E-stop input, a fixed uid.
/// Tests give their own board with a settable clock (Robot::setBoard()).
class BuiltinBoard : public IBoard {
 public:
  explicit BuiltinBoard(const BuiltinBoardConfig&) {}
  bool begin() { return true; }
  uint64_t micros() override {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000u + static_cast<uint64_t>(ts.tv_nsec) / 1000u;
  }
  const char* uid() override { return "EASY0001"; }
};
constexpr const char* kBoardName = "native";
#else
struct BuiltinBoardConfig {
  int estop_pin = -1;
  bool estop_active_high = true;
};
struct BuiltinBoard {
  explicit BuiltinBoard(const BuiltinBoardConfig&) {}
};
constexpr const char* kBoardName = "unsupported";
#endif

}  // namespace detail
}  // namespace easy
}  // namespace robosim
