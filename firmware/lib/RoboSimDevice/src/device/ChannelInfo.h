// ChannelInfo: what a channel reports in CAPABILITIES (DEVICE_PROTOCOL.md §4)
// and how CONFIGURE_JOINT's driver settings reach its drivers.
#pragma once

#include <stdint.h>

#include "../config.h"
#include "protocol/messages.h"

namespace robosim {

/// Applies the "motor" and "encoder" objects of CONFIGURE_JOINT to a channel's
/// drivers (steps per rev, microsteps, encoder CPR...). Optional: a channel
/// without one ignores them. Called while the channel is disabled, before the
/// limits are applied, from poll() with the board lock held. Read the values
/// with protocol::settingNumber / settingInt / settingBool / settingString.
class IDriverSettings {
 public:
  virtual ~IDriverSettings() = default;
  /// `motor` and `encoder` are JSON objects as the host sent them.
  /// false refuses the whole CONFIGURE_JOINT with NACK CONFIG.
  virtual bool configure(const char* motor, const char* encoder) = 0;
  /// Why the last configure() refused, for the NACK's msg (nullptr: the
  /// generic text). Points at the settings' own buffer.
  virtual const char* refusal() const { return nullptr; }
#if ROBOSIM_DUAL_ENCODER
  /// CONFIGURE_JOINT's `encoder2` object (Phase 7, ADR-0025), when given,
  /// after configure() accepted the rest. The device has checked its type,
  /// `ratio` and `invert`; the rest (a `cpr`...) is the board's. false
  /// refuses the CONFIGURE_JOINT (NACK CONFIG). The default takes it as is.
  virtual bool configureJointEncoder(const char* encoder2) {
    (void)encoder2;
    return true;
  }
#endif
};

/// A channel's capabilities. The defaults are FakeDevice's channel
/// (hardware/devices/fake.py), which the simulated channels of the PC build
/// match; a board port sets what its drivers really are.
///
/// The lists point at the caller's data, which must outlive the device
/// (string literals and static arrays).
struct ChannelInfo {
  /// Motor types. CONFIGURE_JOINT with a "type" not in the list → NACK CONFIG.
  protocol::StringList motor;
  /// Encoder types, checked the same way.
  protocol::StringList encoder;
  /// "position", "velocity".
  protocol::StringList control;
  /// Telemetry fields this channel can report.
  const protocol::TelemetryField* telemetry;
  uint8_t telemetry_count;
  /// The channel's own control rate (Hz).
  uint32_t max_rate_hz;
  /// Optional: receives CONFIGURE_JOINT's driver settings.
  IDriverSettings* settings;
  /// Optional: the gain names SET_GAINS takes for this channel, sent in
  /// CAPABILITIES (`gains`, ADR-0011), e.g. {Channel::kGainNames,
  /// Channel::kGainCount} = kp, ki, kd, i_max for a Channel. They must be
  /// names the channel's IChannel::setGains() takes. Empty (the default): the
  /// channel's gains can't be changed while it runs, and it lists no `gains`.
  /// At most protocol::kMaxGains names, each 1 to protocol::kMaxGainName
  /// bytes, no repeats. A device with at least one such channel lists
  /// "pid_tuning" in `features`.
  protocol::StringList gains = {nullptr, 0};
#if ROBOSIM_DUAL_ENCODER
  /// Optional (Phase 7, ADR-0025): the types a second (joint) encoder on this
  /// channel may be, sent in CAPABILITIES (`encoder2`), e.g. {"as5600"} when
  /// the board has one wired (Channel::setJointEncoder). Empty (the default):
  /// no second encoder; CONFIGURE_JOINT's `encoder2` is refused. A device with
  /// at least one such channel lists "dual_encoder" in `features`, and the
  /// channel should list the telemetry field `pos2`.
  protocol::StringList encoder2 = {nullptr, 0};
#endif

  /// FakeDevice's channel: stepper_closed_loop; quadrature or as5047_spi;
  /// position and velocity control; all five telemetry fields; 1 kHz; no
  /// live gains (FakeDevice's default first-order lag has none).
  static ChannelInfo defaults();
  /// The same, with live gains: Channel's kp, ki, kd, i_max (as FakeDevice
  /// with a PID plant, P5-T4).
  static ChannelInfo pidDefaults();
};

}  // namespace robosim
