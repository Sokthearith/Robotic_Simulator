// ClosedLoopStepperSettings: IDriverSettings for a StepDirMotor with a
// TimerEncoder on its shaft. It applies CONFIGURE_JOINT's "motor" and
// "encoder" objects (DEVICE_PROTOCOL.md §3, a hardware profile's
// devices[].channels[], HARDWARE_ABSTRACTION.md §5):
//
//   "motor":   {"type": "stepper_closed_loop", "steps_per_rev": 200, "microsteps": 16}
//   "encoder": {"type": "quadrature", "cpr": 4000}
//
// The same rules and CAPABILITIES as the ESP32 port's class of the same name
// (boards/esp32/ClosedLoopStepperSettings.h), which can't be shared as it is:
// it is built only for the ESP32 and takes the ESP32 driver types. Every key
// is optional (a missing one keeps the current value). Anything else is
// refused, so the whole CONFIGURE_JOINT gets NACK CONFIG and nothing changes:
// another type, an unknown key, a value of the wrong type or out of range.
// `microsteps` is what the driver is set to (its pins or jumpers); this
// firmware can't change it, only use it for the scale.
#pragma once

#if !defined(ARDUINO_ARCH_STM32)
#error "boards/stm32 builds only for an STM32 with stm32duino (PlatformIO env stm32_nucleo_f446re)"
#endif

#include <stdint.h>

#include "../../device/ChannelInfo.h"
#include "StepDirMotor.h"
#include "TimerEncoder.h"

namespace robosim {
namespace stm32 {

class ClosedLoopStepperSettings : public IDriverSettings {
 public:
  static constexpr uint32_t kMaxStepsPerRev = 100000;
  static constexpr uint32_t kMaxMicrosteps = 256;  // a power of two, 1..256
  static constexpr uint32_t kMaxCpr = 1u << 24;

  ClosedLoopStepperSettings(StepDirMotor& motor, TimerEncoder& encoder)
      : motor_(motor), encoder_(encoder) {}

  bool configure(const char* motor, const char* encoder) override;

  /// The ChannelInfo for CAPABILITIES: this motor and encoder type, position
  /// and velocity control, the telemetry it can report (no current sensor,
  /// so no "cur"), 1 kHz, and these settings.
  ChannelInfo channelInfo();

 private:
  StepDirMotor& motor_;
  TimerEncoder& encoder_;
};

}  // namespace stm32
}  // namespace robosim
