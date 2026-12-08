// board_config.h: the owner's ESP32 → CAN → ODrive bench
// (docs/boards/esp32-can-odrive.md, ADR-0014).
//
// Values marked "OWNER BENCH" come from the owner (2026-12-08) and the v6
// prototype (legacy/v6, DCLabRobot: `CanBus can(5, 4, 500000)` for TWAI,
// `CanBus::mcp2515(5, 250000, 8000000)` for the MCP2515 module). Values marked
// "PLACEHOLDER (NEEDS_HUMAN)" are guesses to confirm before a motor turns:
//
//   grep -rn "PLACEHOLDER (NEEDS_HUMAN)" firmware/src/esp32_odrive/
//
// The gear ratio (1:100), direction and zero offset are not here: the
// firmware works at the motor shaft and the host's hardware profile maps
// joint to motor (profiles/esp32_odrive_can.example.yaml).
#pragma once

#include <stdint.h>

#include <boards/esp32/Esp32Board.h>

namespace board {

// ---- identity (HELLO_ACK) ------------------------------------------------------
constexpr const char* kDeviceName = "robosim-esp32-odrive";
constexpr const char* kBoardName = "firebeetle2-esp32e-odrive";  // OWNER BENCH
constexpr const char* kFwVersion = "0.1.0";  // the RoboSimDevice library version

// ---- host link -------------------------------------------------------------------
// The FireBeetle 2 ESP32-E's USB-C (its USB-serial chip) on UART0.  OWNER BENCH
constexpr uint32_t kBaud = 921600;       // the protocol's default speed
constexpr size_t kRxBufferBytes = 4096;  // several 512-byte lines between two polls
constexpr size_t kTxBufferBytes = 4096;

// ---- CAN, TWAI back end (env esp32_odrive, the default) ------------------------------
// The ESP32's own CAN controller and a TJA1050 or MCP2562 transceiver.
constexpr int kTwaiTxPin = 5;  // to the transceiver's TXD  OWNER BENCH (DCLabRobot)
constexpr int kTwaiRxPin = 4;  // from the transceiver's RXD (5 V on a TJA1050: divide it)  OWNER BENCH (DCLabRobot)

// ---- CAN, MCP2515 back end (env esp32_odrive_mcp2515) ---------------------------------
// The blue MCP2515 + TJA1050 module on VSPI. Its SO (MISO) line is 5 V: a
// 1 kΩ / 2 kΩ divider to GPIO 19. Options A and B both use GPIO 5.
constexpr int kMcpCsPin = 5;     // OWNER BENCH
constexpr int kMcpSckPin = 18;   // OWNER BENCH
constexpr int kMcpMisoPin = 19;  // through the divider  OWNER BENCH
constexpr int kMcpMosiPin = 23;  // OWNER BENCH
constexpr uint32_t kMcpCrystalHz = 8000000;  // "8.000" on the module's crystal  OWNER BENCH

// ---- the bus and the drive ---------------------------------------------------------
constexpr uint32_t kCanBitrate = 250000;  // = the ODrive's can.config.baud_rate  OWNER BENCH
constexpr uint8_t kNodeId = 2;  // axis0's can.config.node_id on the MKS ODrive Mini  OWNER BENCH

// The ODrive's own gains (odrivetool: axis0.controller.config.*). Nothing is
// pushed at boot: the drive keeps its saved gains. The channel reports these
// values; with kGainsMatchDrive false (the default) a SET_GAINS that names
// vel_gain must also name vel_integrator_gain (one CAN frame carries both),
// so no frame ever carries a gain the drive wasn't given. Set them to what the
// drive holds and kGainsMatchDrive true to allow one-name changes.
// ODrive 0.5 defaults:
constexpr float kPosGain = 20.0f;                // (turns/s)/turn  PLACEHOLDER (NEEDS_HUMAN)
constexpr float kVelGain = 1.0f / 6.0f;          // Nm/(turns/s)   PLACEHOLDER (NEEDS_HUMAN)
constexpr float kVelIntegratorGain = 1.0f / 3.0f;  // Nm/turn      PLACEHOLDER (NEEDS_HUMAN)
constexpr bool kGainsMatchDrive = false;         // PLACEHOLDER (NEEDS_HUMAN)

// The motor current limit (A). Every ENABLE writes it into the ODrive
// (Set_Limits, with the speed limit), replacing the
// odrv0.axis0.motor.config.current_lim you set in odrivetool. So put the
// same value here, or a lower one; on the bench keep it low (about a third of
// the motor's rating, SAFETY.md §3). 0 means "not set yet": the firmware
// then refuses ENABLE with "current limit not set: set kCurrentLimitA in
// board_config.h", as it refuses ENABLE while the E-stop isn't wired.
constexpr float kCurrentLimitA = 0.0f;  // motor.config.current_lim  PLACEHOLDER (NEEDS_HUMAN)

// The following-error threshold at the motor shaft (rad); above it the
// channel puts the axis in IDLE and latches FOLLOWING_ERROR (SAFETY.md rule 6).
// 0.5 rad at the motor is 0.29° at the joint behind 1:100.
constexpr float kFollowingErrorRad = 0.5f;  // PLACEHOLDER (NEEDS_HUMAN)

// ---- E-stop input --------------------------------------------------------------------
// A normally closed contact between this pin and GND, with a pull-up: running
// = LOW; pressed, or a wire broken or unplugged = HIGH = E-stop (fail-safe:
// with nothing wired the device refuses ENABLE). The E-stop must also cut the
// ODrive's DC supply in hardware (SAFETY.md §1).
constexpr int kEstopPin = 13;             // PLACEHOLDER (NEEDS_HUMAN)
constexpr bool kEstopActiveHigh = true;   // NC contact to GND  PLACEHOLDER (NEEDS_HUMAN)
constexpr bool kEstopPullup = true;       // PLACEHOLDER (NEEDS_HUMAN)
constexpr uint32_t kEstopReleaseMs = 50;  // contact bounce on release  PLACEHOLDER (NEEDS_HUMAN)

// ---- the structures the port takes ------------------------------------------------------

inline robosim::esp32::Esp32BoardConfig boardConfig() {
  robosim::esp32::Esp32BoardConfig c;
  c.estop_pin = kEstopPin;
  c.estop_active_high = kEstopActiveHigh;
  c.estop_pullup = kEstopPullup;
  c.estop_release_ms = kEstopReleaseMs;
  c.vbus_pin = -1;  // the ODrive measures its own bus voltage
  return c;
}

}  // namespace board
