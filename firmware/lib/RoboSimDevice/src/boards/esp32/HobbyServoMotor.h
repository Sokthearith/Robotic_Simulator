// HobbyServoMotor: IMotor for an RC (hobby) servo on an ESP32 (Phase 7,
// ADR-0026; motor type "rc_servo"), on the LEDC PWM peripheral: 50 Hz, 14-bit
// duty (about 1.2 µs per step).
//
// The angle-to-pulse rule, the clamping and the safety rules are
// ServoMotorBase's: no pulses while disabled (duty 0: the pin stays low),
// enable() starts them at the park angle, settings change only while
// disabled. The servo's power comes from its own supply (5-6 V, amps when it
// stalls), never from the board's 3.3 V or USB; the grounds are joined.
//
// Threading: setOutput() runs in the control task; enable() and disable() in
// poll(), both under the board lock (Channel).
#pragma once

#if !defined(ESP_PLATFORM) || !defined(ARDUINO)
#error "boards/esp32/HobbyServoMotor needs an ESP32 with the Arduino core"
#endif

#include <stdint.h>

#include "../../channel/ServoMotorBase.h"

namespace robosim {
namespace esp32 {

class HobbyServoMotor : public ServoMotorBase {
 public:
  static constexpr uint32_t kFrequencyHz = 50;
  static constexpr uint8_t kResolutionBits = 14;
  static constexpr uint32_t kPeriodUs = 1000000 / kFrequencyHz;

  HobbyServoMotor(int pin, const ServoSettings& settings) : ServoMotorBase(settings), pin_(pin) {}
  HobbyServoMotor(const HobbyServoMotor&) = delete;
  HobbyServoMotor& operator=(const HobbyServoMotor&) = delete;

  /// Attach the pin to LEDC at duty 0 (no pulses). false: no pin, an LEDC
  /// channel couldn't be had, or the settings aren't valid; the servo then
  /// never enables.
  bool begin();

 protected:
  void writePulse(uint16_t us) override;
  void stopPulses() override;

 private:
  int pin_;
  bool attached_ = false;
};

}  // namespace esp32
}  // namespace robosim
