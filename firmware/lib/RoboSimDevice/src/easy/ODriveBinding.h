// The one place where the simple API meets the ODrive channel driver and the
// CAN back ends of P5-T11 (ADR-0014): ODriveBinding.cpp builds
//   - CanBus::twai(...)    → esp32::TwaiCanBus     (boards/esp32/can/, P5-T11)
//   - CanBus::mcp2515(...) → esp32::Mcp2515CanBus  (boards/esp32/can/, P5-T11; autowp-mcp2515)
//   - either, on the PC    → SimCanBus             (sim/, P5-T10)
//   - ODrive(can, node)    → ODriveChannel         (odrive/, P5-T11), plus a
//                            SimODrive on the bus on the PC
//
// ROBOSIM_EASY_ODRIVE is 1 once odrive/ODriveChannel.h is in the library.
// Until then addJoint(name, ODrive(...)) fails with a clear "# robosim:" line
// and the rest of the API works.
// TODO(P5-T12, after P5-T11 merges): check the binding against the merged
// ODriveChannel / TwaiCanBus / Mcp2515CanBus headers and turn on the ODrive
// tests in firmware/test/test_easy/.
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
