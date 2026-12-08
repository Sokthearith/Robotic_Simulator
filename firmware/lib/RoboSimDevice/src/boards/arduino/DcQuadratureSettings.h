// DcQuadratureSettings: IDriverSettings and ChannelInfo for a channel made of
// a brushed DC motor (PwmHBridgeMotor) and a quadrature encoder
// (InterruptQuadratureEncoder). It applies CONFIGURE_JOINT's "motor" and
// "encoder" objects (DEVICE_PROTOCOL.md §3, a hardware profile's
// devices[].channels[], HARDWARE_ABSTRACTION.md §5):
//
//   "motor":   {"type": "dc"}
//   "encoder": {"type": "quadrature", "cpr": 1320}
//
// Every key is optional (a missing one keeps the current value). Anything
// else is refused, so the whole CONFIGURE_JOINT gets NACK CONFIG and nothing
// changes: another type, an unknown key (a typo like "cpm" must not be
// ignored: the scale would be silently wrong), a value of the wrong type or
// out of range. The motor has no setting to send: its pins and deadband are
// the board's (board_config.h).
//
// CAPABILITIES for the channel: motor "dc", encoder "quadrature", position
// and velocity control, telemetry pos, vel, err, out (no current sensor, so
// no "cur"), and the board's control rate as max_rate_hz.
#pragma once

#if !defined(ARDUINO)
#error "boards/arduino needs the Arduino core (PlatformIO env arduino_mega2560)"
#endif

#include <stdint.h>

#include "../../device/ChannelInfo.h"
#include "InterruptQuadratureEncoder.h"
#include "PwmHBridgeMotor.h"

namespace robosim {
namespace arduino {

class DcQuadratureSettings : public IDriverSettings {
 public:
  /// The motor type this channel reports and accepts.
  static constexpr const char* kMotorType = "dc";
  /// The encoder type.
  static constexpr const char* kEncoderType = "quadrature";

  DcQuadratureSettings(PwmHBridgeMotor& motor, InterruptQuadratureEncoder& encoder)
      : motor_(motor), encoder_(encoder) {}

  bool configure(const char* motor, const char* encoder) override;

  /// The ChannelInfo for CAPABILITIES, with `control_hz` (the board's control
  /// rate, ArduinoBoard::controlHz()) as max_rate_hz, and these settings.
  ChannelInfo channelInfo(uint32_t control_hz);

 private:
  PwmHBridgeMotor& motor_;
  InterruptQuadratureEncoder& encoder_;
};

}  // namespace arduino
}  // namespace robosim
