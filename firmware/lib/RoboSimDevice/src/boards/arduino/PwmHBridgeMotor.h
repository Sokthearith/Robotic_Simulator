// PwmHBridgeMotor: IMotor for a brushed DC motor through an H-bridge driver
// (HARDWARE_ABSTRACTION.md §6), with plain Arduino calls (analogWrite,
// digitalWrite).
//
// Two common wirings:
// - IN1/IN2 + PWM (L298N, TB6612FNG, L9110S with a separate PWM): forward =
//   IN1 high, IN2 low; reverse = IN1 low, IN2 high; the speed is the duty on
//   the PWM pin (L298N: ENA/ENB, jumper removed; TB6612FNG: PWMA/PWMB).
// - DIR + PWM (Cytron MD10C, Pololu DRV8838/MC33926 in that mode): set
//   `in2_pin` to -1 and `in1_pin` is the DIR pin (high = forward).
// - Dual PWM, "in_in" (DRV8871, TB6612FNG with PWM tied high, L298N with
//   ENA jumpered, BTS7960 RPWM/LPWM): set `pwm_pin` to -1; IN1 and IN2 are
//   both PWM pins. Forward = the duty on IN1, IN2 low; reverse = the duty on
//   IN2, IN1 low; off = both low (coast). Both inputs are never high
//   together, and a direction change sets both to duty 0 first.
// Plus an optional enable pin with a configurable level (TB6612FNG STBY,
// VNH5019 EN, BTS7960 R_EN + L_EN tied together).
//
// setOutput(u): `u` is a normalised effort, -1 .. 1 (MotorCapabilities:
// max_output 1, velocity_output false: a DC motor's command is a voltage,
// not a speed). The sign picks the direction (flipped by `invert`), |u| the
// duty: duty = round(|u| × pwm_max), at least 1.
// Deadband: |u| <= `deadband` is "off": duty 0 and both bridge inputs low
// (coast). It keeps the bridge quiet around the target, where a duty too
// small to turn a geared motor would only make it hum.
//
// Safety:
// - begin() drives the enable pin inactive and the PWM and IN pins low
//   before anything else; the motor starts disabled (SAFETY.md rule 1).
//   Between reset and begin() the pins are inputs (floating): drivers that
//   would run with a floating input need pull-downs on the board (an L298N
//   module's IN pins have none: keep its motor supply off until setup() ran).
// - disable() sets duty 0, both inputs low (coast) and the enable inactive;
//   setOutput() is ignored until enable().
// - A direction change goes through duty 0 first, so the bridge never
//   drives the old direction with the new input levels.
//
// With ArduinoBoard's Timer1 control tick (AVR), the PWM pins must not be
// Timer1 pins (Mega 11, 12; Uno 9, 10): begin() refuses one. On the Mega the
// other PWM pins run at about 490 Hz (pins 4 and 13: 980 Hz), the Arduino
// default; this driver doesn't change the PWM frequency there. On an ESP32
// (analogWrite is the LEDC peripheral) `pwm_hz` sets it: 0 keeps the core's
// 1 kHz; 20000 takes the whine out of the audible range.
//
// Threading: setOutput() runs in the control tick; enable() and disable()
// run in poll() under the board lock (Channel). No interrupt touches it.
#pragma once

#if !defined(ARDUINO)
#error "boards/arduino needs the Arduino core (PlatformIO env arduino_mega2560)"
#endif

#include <stdint.h>

#include "../../channel/IMotor.h"

namespace robosim {
namespace arduino {

/// The board's values come from the application (board_config.h). A pin of -1
/// means "not wired"; begin() refuses a missing PWM or IN1/DIR pin.
struct PwmHBridgeConfig {
  int pwm_pin = -1;  ///< analogWrite() pin: the duty; -1: dual PWM (in_in) on IN1 and IN2
  int in1_pin = -1;  ///< IN1, or DIR when in2_pin is -1
  int in2_pin = -1;  ///< IN2; -1 for a DIR + PWM driver
  int en_pin = -1;   ///< enable / standby; -1: none (the bridge is on when PWM > 0)
  /// The enable level that powers the bridge (TB6612FNG STBY: high).
  bool en_active_high = true;
  /// Swap the direction (a motor wired the other way round).
  bool invert = false;
  /// |u| at or below this is off (0 .. 0.5).
  float deadband = 0.0f;
  /// analogWrite() full scale: 255 with the default 8-bit resolution.
  uint16_t pwm_max = 255;
#if defined(ESP_PLATFORM)
  /// The PWM frequency (Hz) on an ESP32; 0: the core's default (1 kHz).
  uint32_t pwm_hz = 0;
#endif
};

class PwmHBridgeMotor : public IMotor {
 public:
  explicit PwmHBridgeMotor(const PwmHBridgeConfig& config) : config_(config) {}
  PwmHBridgeMotor(const PwmHBridgeMotor&) = delete;
  PwmHBridgeMotor& operator=(const PwmHBridgeMotor&) = delete;

  /// Pins to a safe state (enable inactive, PWM and IN low). Call it first in
  /// setup(). false: a pin is missing or unusable, or a setting is out of
  /// range; the motor then never enables.
  bool begin();

  /// The duty last written (0 .. pwm_max) and the direction (+1 forward,
  /// -1 reverse, 0 off: both inputs low), for diagnostics.
  uint16_t duty() const { return duty_; }
  int8_t direction() const { return dir_; }

  // IMotor
  void enable() override;
  void disable() override;
  bool enabled() const override { return enabled_; }
  void setOutput(float u) override;
  MotorCapabilities capabilities() const override;

  /// Dual PWM (in_in): no PWM pin, IN1 and IN2 carry the duty.
  bool inIn() const { return config_.pwm_pin < 0 && config_.in2_pin >= 0; }

 private:
  void writeBridge(int8_t dir, uint16_t duty);
  void writeEnable(bool on);

  PwmHBridgeConfig config_;
  bool ready_ = false;
  volatile bool enabled_ = false;
  uint16_t duty_ = 0;
  int8_t dir_ = 0;
};

}  // namespace arduino
}  // namespace robosim
