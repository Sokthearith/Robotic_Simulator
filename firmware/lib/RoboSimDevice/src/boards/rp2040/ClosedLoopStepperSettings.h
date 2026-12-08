// ClosedLoopStepperSettings (RP2040): IDriverSettings for a PioStepMotor with
// a PioQuadratureEncoder on its shaft. The same rules, keys and limits as the
// ESP32 port's (boards/esp32/ClosedLoopStepperSettings.h), for the RP2040's
// driver types (that one is written for the ESP32's drivers). It applies
// CONFIGURE_JOINT's "motor" and "encoder" objects (DEVICE_PROTOCOL.md §3, a
// hardware profile's devices[].channels[], HARDWARE_ABSTRACTION.md §5):
//
//   "motor":   {"type": "stepper_closed_loop", "steps_per_rev": 200, "microsteps": 16}
//   "encoder": {"type": "quadrature", "cpr": 4000}
//
// Every key is optional (a missing one keeps the current value). Anything
// else is refused, so the whole CONFIGURE_JOINT gets NACK CONFIG and nothing
// changes: another type, an unknown key (a typo like "microstep" must not be
// ignored: the scale would be silently wrong), a value of the wrong type or
// out of range. `microsteps` is what the driver is set to (its pins or
// jumpers); this firmware can't change it, only use it for the scale.
#pragma once

#if !defined(ARDUINO_ARCH_RP2040)
#error "boards/rp2040 builds only for an RP2040 (PlatformIO env rp2040_pico)"
#endif

#include <stdint.h>

#include "../../device/ChannelInfo.h"
#include "PioQuadratureEncoder.h"
#include "PioStepMotor.h"

namespace robosim {
namespace rp2040 {

class ClosedLoopStepperSettings : public IDriverSettings {
 public:
  static constexpr uint32_t kMaxStepsPerRev = 100000;
  static constexpr uint32_t kMaxMicrosteps = 256;  // a power of two, 1..256
  static constexpr uint32_t kMaxCpr = 1u << 24;

  ClosedLoopStepperSettings(PioStepMotor& motor, PioQuadratureEncoder& encoder)
      : motor_(motor), encoder_(encoder) {}

  bool configure(const char* motor, const char* encoder) override;

  /// The ChannelInfo for CAPABILITIES: this motor and encoder type, position
  /// and velocity control, the telemetry it can report (no current sensor,
  /// so no "cur"), 1 kHz, and these settings.
  ChannelInfo channelInfo();

 private:
  PioStepMotor& motor_;
  PioQuadratureEncoder& encoder_;
};

}  // namespace rp2040
}  // namespace robosim
