// RoboSim.h: the simple Arduino API of RoboSimDevice (ADR-0015).
// docs/ARDUINO_API.md is the guide; the examples are in examples/.
//
//     #include <RoboSim.h>
//
//     CanBus can = CanBus::mcp2515(5, 250000, 8000000);  // CS pin, bit/s, crystal
//
//     void setup() {
//       robot.addJoint("joint_1", ODrive(can, 2));        // CAN node 2 = channel 0
//       robot.begin();                                   // USB serial, 921600 baud
//     }
//
//     void loop() { robot.update(); }
//
// The sketch says which drivers and pins a joint has. The gear ratio, the
// limits and the gains are set on the computer (the robot file and the
// hardware profile), so there is one place for them.
//
// `robot` is the one global Robot (easy/Robot.h). The drivers (StepDir,
// ODrive, CanBus...) are in namespace robosim::easy, which this header opens
// for the sketch; define ROBOSIM_NO_USING_NAMESPACE before including it to
// keep it closed.
//
// Boards: ESP32 (Arduino core). The PC build compiles it too, with simulated
// motors, for the tests. Other boards keep the full RoboSimDevice API.
#pragma once

#include "easy/Platform.h"

#if ROBOSIM_EASY_PLATFORM == 0
#error "RoboSim.h runs on ESP32 boards for now: pick an ESP32 in Tools > Board. " \
    "Other boards use <RoboSimDevice.h> (docs/HARDWARE_ABSTRACTION.md)."
#endif

#include "easy/Drivers.h"
#include "easy/Robot.h"

#if ROBOSIM_EASY_PLATFORM == ROBOSIM_EASY_PLATFORM_ESP32
#include "easy/WiFiLink.h"
#endif

/// The library version (library.json, library.properties).
#define ROBOSIM_VERSION "0.1.0"

/// The robot. Static storage; never destroyed while the board runs.
inline robosim::easy::Robot robot;

#if !defined(ROBOSIM_NO_USING_NAMESPACE)
using namespace robosim::easy;
#endif
