// What each platform supplies to the Robot (internal to the simple API).
//
// The builders construct a joint's driver objects in `mem` (a slot of
// sizes::kJointBytes bytes, aligned for any type, inside the Robot) with
// placement new: no heap. On failure they return nullptr and set `*error` to
// a short text for the "# robosim:" line. The motor drivers are begun at
// once, so their pins are safe (driver off) from addJoint() on (SAFETY.md
// rule 1).
//
//   PlatformEsp32.cpp / PlatformNative.cpp   buildStepDir, buildPwmHBridge, buildServo,
//                                            buildEncoderOnly, the control task
//   ODriveBinding.cpp                        buildCanBus, buildODrive (ODriveChannel)
#pragma once

#include <stddef.h>

#include "../can/ICanBus.h"
#include "Drivers.h"
#include "Parts.h"
#include "Platform.h"

namespace robosim {
namespace easy {
namespace detail {

/// A CAN bus the robot built, in a bus slot.
class CanBusParts {
 public:
  virtual ~CanBusParts() = default;
  virtual ICanBus& bus() = 0;
  /// Before each control tick (the PC build's SimCanBus moves its clock here).
  virtual void beforeTick(float dt) { (void)dt; }
};

JointParts* buildStepDir(void* mem, const StepDir& driver, const EncoderSpec* encoder,
                         const char** error);
JointParts* buildPwmHBridge(void* mem, const PwmHBridge& driver, const EncoderSpec& encoder,
                            const char** error);
/// An RC servo (Phase 7): its pulses start only at ENABLE.
JointParts* buildServo(void* mem, const Servo& driver, const char** error);
/// An encoder with no motor (Phase 7): motor type "none".
JointParts* buildEncoderOnly(void* mem, const EncoderSpec& encoder, const char** error);

/// The encoder `e` built in `box` (an ODrive joint's joint encoder). On the
/// PC build it reads `angle(source)` (rad); on a board the real part.
IEncoder* buildEncoder(EncoderBox& box, const EncoderSpec& e, float (*angle)(const void*),
                       const void* source);

/// Build and begin the bus `d` in `mem` (sizes::kCanBusBytes).
CanBusParts* buildCanBus(void* mem, const CanBus& d, const char** error);
/// An ODrive axis on `bus` (built by buildCanBus()).
JointParts* buildODrive(void* mem, CanBusParts& bus, const ODrive& driver, const char** error);

/// Start the board (lock, E-stop input, uid).
bool beginBoard(BuiltinBoard& board);
/// Run `fn(arg, 0.001f)` at 1 kHz in the board's own control task. false:
/// this platform has none; robot.update() then runs the ticks.
bool startControlTask(BuiltinBoard& board, void (*fn)(void* arg, float dt), void* arg);

}  // namespace detail
}  // namespace easy
}  // namespace robosim
