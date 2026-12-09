// IChannel: what RoboSimDevice needs from a channel (HARDWARE_ABSTRACTION.md §6,
// DEVICE_PROTOCOL.md §3-6). The device drives every channel through it.
//
// Channel (Channel.h) implements it with the loop on this board: encoder,
// trajectory, PID, motor. A channel whose loop runs elsewhere (an ODrive over
// CAN, ADR-0014) implements it by forwarding to that drive, without changing
// Channel. Either way the protocol rules are the same, and FakeDevice
// (hardware/devices/fake.py) is the reference for every answer:
//
// - motion (setPosition, setVelocity) needs enabled, no latched fault, and an
//   ENABLE after the last CLEAR_FAULT; otherwise NotEnabled or Faulted;
// - a target outside [min, max] or a speed over `vel` is refused (Limit),
//   compared in double, before any narrowing;
// - the first latched fault keeps its code until clearFault(); raiseFault()
//   does the fault's §6 action anyway;
// - setGains() never moves the target, resets the trajectory or clears a fault.
//
// Threading: the device calls everything from poll() under IBoard::lock(),
// and update() from controlTick() under the same lock.
#pragma once

#include <stdint.h>

#include "../config.h"
#include "Types.h"

namespace robosim {

class IChannel {
 public:
  /// Start: motor disabled (SAFETY.md rule 1). false: the feedback didn't
  /// start (the channel latches a fault when it notices).
  virtual bool begin() = 0;

  /// CONFIGURE_JOINT. `pid` nullptr keeps the current gains. Refused with
  /// Config while enabled, or if a value is invalid.
  virtual Result configure(const Limits& limits, const PidGains* pid, StopMode stop_mode) = 0;

  /// ENABLE: Faulted while a fault is latched; otherwise powers the motor and
  /// holds where it is.
  virtual Result enable() = 0;
  /// Called by the device for every channel of an ENABLE before any of them
  /// is enabled: anything but Ok refuses the whole ENABLE (nothing enabled),
  /// NACKed with that result's code (Faulted: the latched fault's) and
  /// refusal() as the message. A channel may latch a fault here (an ODrive
  /// that doesn't answer: DRIVER). The default: Ok.
  virtual Result checkEnable() { return Result::Ok; }
  /// Why the last checkEnable() or setGains() wasn't Ok, for the NACK's
  /// msg; nullptr: the device's generic text.
  virtual const char* refusal() const { return nullptr; }
  /// SET_POSITION. `vel_max` caps the speed of this move (> 0; infinity: no cap).
  virtual Result setPosition(double pos, double vel_max) = 0;
  /// SET_VELOCITY.
  virtual Result setVelocity(double vel) = 0;
  /// STOP mode, and DISABLE (StopMode::Disable). Decel and Hold do nothing
  /// on a disabled channel.
  virtual void stop(StopMode mode) = 0;
  /// One control tick of `dt` seconds (controlTick(), 1 kHz).
  virtual void update(float dt) = 0;
  /// SET_ZERO: the current measured position becomes `pos`. Nothing moves.
  virtual Result setZero(float pos) = 0;

  /// Latch a fault raised outside the channel (watchdog, E-stop, a test) and
  /// do its §6 action: LIMIT → decel; WATCHDOG → the configured stop_mode;
  /// anything else → disable.
  virtual void raiseFault(Fault code) = 0;
  /// CLEAR_FAULT: drop the latched fault; motion then needs ENABLE again.
  virtual void clearFault() = 0;
  /// A fault latched since the last call (once per fault), for FAULT.
  virtual bool takeNewFault(Fault& code) = 0;

  /// STATUS: enabled, homed, the latched fault.
  virtual ChannelState state() const = 0;
  /// TELEMETRY and FEEDBACK values, as of the last update().
  virtual float telemetry(Signal signal) const = 0;

  /// SET_GAINS (ADR-0011), enabled or not: all of `gains` or none of them.
  /// The names are the channel's `gains` (ChannelInfo); the device has
  /// checked them. Invalid when a name is unknown or a value doesn't fit
  /// (not finite or < 0 once narrowed). Names not given keep their value.
  virtual Result setGains(const GainSetting* gains, uint8_t count) = 0;

  // --- Phase 7 (each behind its config.h switch: no vtable slot without it) ---
#if ROBOSIM_DUAL_ENCODER || ROBOSIM_TEST_MOVE
  /// CONFIGURE_JOINT's encoder2, pid_source and test_move_max, checked by the
  /// device (the joint encoder's type, ratio and invert; pid_source joint
  /// only with encoder2). Called while disabled, before configure(); every
  /// CONFIGURE_JOINT gives the whole set (absent fields: the defaults).
  /// NotSupported: the channel can't do it (NACK NOT_SUPPORTED); Config: it
  /// has no joint encoder. The default: a channel without a joint encoder.
  virtual Result configureExtras(const JointExtras& extras) {
    return extras.encoder2 || extras.pid_source == PidSource::Joint ? Result::NotSupported
                                                                    : Result::Ok;
  }
#endif
#if ROBOSIM_GET_GAINS
  /// GET_GAINS (ADR-0027): the live value of one of the channel's `gains`
  /// names. false: it has no value for it (left out of GAINS).
  virtual bool gain(const char* name, float* value) const {
    (void)name;
    (void)value;
    return false;
  }
#endif
#if ROBOSIM_TEST_MOVE
  /// TEST_MOVE (ADR-0029): open loop, bounded on the channel. Refused unless
  /// disabled with no fault (Config / Faulted), with a motor (NoMotor) that
  /// takes an effort or a speed (NotSupported: an RC servo, a drive), and
  /// with test_move_max set (Config) and |travel| <= it (Limit). While it runs
  /// the channel reports enabled; it ends on travel, timeout, or any stop.
  virtual Result testMove(double travel, float duty, uint32_t timeout_ms) {
    (void)travel;
    (void)duty;
    (void)timeout_ms;
    return Result::NotSupported;
  }
  /// A TEST_MOVE that ended since the last call (once each), for TEST_MOVE_DONE.
  virtual bool takeTestMoveDone(TestMoveResult& result) {
    (void)result;
    return false;
  }
#endif

 protected:
  // Not deleted through this interface: no virtual destructor (and no
  // vtable slots for one; on AVR every vtable lives in RAM).
  ~IChannel() = default;
};

}  // namespace robosim
