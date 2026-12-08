// The one place where the simple API meets the ODrive channel driver and the
// CAN back ends (ADR-0014): ODriveBinding.cpp builds
//   - CanBus::twai(...)    → esp32::TwaiCanBus     (boards/esp32/can/)
//   - CanBus::mcp2515(...) → esp32::Mcp2515CanBus  (boards/esp32/can/; needs autowp-mcp2515)
//   - either, on the PC    → SimCanBus             (sim/)
//   - ODrive(can, node)    → ODriveChannel         (odrive/), plus a SimODrive
//                            on the bus on the PC
//
// ROBOSIM_EASY_ODRIVE is 1 when odrive/ODriveChannel.h is in the library (it
// is in this one); without it addJoint(name, ODrive(...)) fails with a clear
// "# robosim:" line and the rest of the API works.
#pragma once

#if !defined(ROBOSIM_EASY_ODRIVE)
#if defined(__has_include)
#if __has_include("../odrive/ODriveChannel.h")
#define ROBOSIM_EASY_ODRIVE 1
#endif
#endif
#endif
#if !defined(ROBOSIM_EASY_ODRIVE)
#define ROBOSIM_EASY_ODRIVE 0
#endif
