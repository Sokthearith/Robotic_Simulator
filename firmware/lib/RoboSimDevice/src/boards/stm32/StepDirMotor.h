// StepDirMotor: IMotor for a step/dir stepper driver on an STM32
// (HARDWARE_ABSTRACTION.md §6), the STM32 twin of boards/esp32/StepDirMotor.
// With an encoder on the shaft it is a closed-loop stepper: the Channel's
// controller output is a speed, which this driver turns into a step rate.
//
// setOutput(u): exactly the ESP32 port's semantics. `u` is a velocity in rad/s
// at the motor shaft (MotorCapabilities::velocity_output), clamped to
// ±max_output = max_step_rate / steps_per_rad. The step rate is
// u × steps_per_rev × microsteps / 2π steps/s; below kMinStepRate (0.5
// steps/s) the motor stands still. Same capabilities() too.
//
// Pulse generation: entirely in timer hardware, no interrupt. The STEP pin is
// a 32-bit timer's output-compare channel (TIM2 or TIM5 on an F446) in PWM
// mode 1, the timer counting at 10 MHz:
//
//   counter  0 ......... pulse ................................. ARR | 0 ...
//   STEP     ‾‾‾‾‾‾‾‾‾‾‾‾|_____________________________________________|‾‾‾‾
//            ^ a step: the rising edge, at each update event (counter → 0)
//
// The pulse width (the compare value) is fixed: the shortest half-period, so
// at the maximum rate the duty is 50 %. The period (ARR) is written with
// preload off, so a new speed applies to the step being timed now: the next
// rising edge comes one new period after the last one, or at once if that
// is already past (the counter is beyond the new ARR: an update event is
// forced). That is the ESP32's "next edge = last edge + period" rule, and a
// new speed starts within one control tick (1 ms) even after a slow rate.
// setOutput() runs in the control interrupt, enable()/disable() under the
// board lock, so the timer registers have one writer at a time.
//
// Safety:
// - begin() drives EN inactive before the pin becomes an output, and STEP
//   low. Between reset and begin() the pins float: the board needs a resistor
//   that holds EN at its inactive level (SAFETY.md rule 1). It starts disabled.
// - disable() stops the counter, drives EN inactive and forces STEP low at
//   once; setOutput() is ignored until enable().
// - DIR changes only while STEP is low with the counter stopped; the next
//   rising edge comes one shortest half-period later, never sooner than
//   `dir_setup_us`. A reversal (or a stop) that finds a pulse running lets it
//   finish and is applied at the next tick.
// - Standing still lets a running pulse finish, then stops the counter.
#pragma once

#if !defined(ARDUINO_ARCH_STM32)
#error "boards/stm32 builds only for an STM32 with stm32duino (PlatformIO env stm32_nucleo_f446re)"
#endif

#include <Arduino.h>
#include <HardwareTimer.h>
#include <stdint.h>

#include "../../channel/IMotor.h"

namespace robosim {
namespace stm32 {

/// The board's values come from the application (board_config.h). The
/// defaults here are deliberately unusable where a part's datasheet must
/// decide: begin() refuses a zero rate or resolution.
struct StepDirConfig {
  /// The STEP pin: a channel of a 32-bit timer (TIM2 or TIM5), from the
  /// core's pin map (e.g. PB10 = TIM2_CH3). Not a complementary (CHxN) output.
  int step_pin = -1;
  int dir_pin = -1;
  int en_pin = -1;  ///< -1: no enable pin (the driver is always powered)
  /// EN level that powers the driver, from its datasheet (A4988, DRV8825 and
  /// TMC2209 are active low).
  bool en_active_high = false;
  /// Swap the direction (a motor wired the other way round).
  bool dir_invert = false;
  /// The fastest step rate the driver and motor take (steps/s).
  uint32_t max_step_rate = 0;
  /// The driver's DIR-to-STEP setup time (µs). The shortest half-period is
  /// never below it.
  uint32_t dir_setup_us = 0;
  /// Full steps per motor revolution (1.8° → 200).
  uint32_t steps_per_rev = 0;
  /// Microsteps per full step, as set on the driver (pins or jumpers).
  uint32_t microsteps = 0;
};

class StepDirMotor : public IMotor {
 public:
  /// Below this rate (steps/s) the motor is commanded to stand still.
  static constexpr float kMinStepRate = 0.5f;
  /// The step timer's counting rate (Hz), from its clock and prescaler.
  static constexpr uint32_t kTimerHz = 10000000;

  explicit StepDirMotor(const StepDirConfig& config);
  StepDirMotor(const StepDirMotor&) = delete;
  StepDirMotor& operator=(const StepDirMotor&) = delete;

  /// Pins to a safe state (EN inactive, STEP low), then the step timer.
  /// Call it first in setup(). false: a pin is missing, STEP isn't on a
  /// 32-bit timer channel, or a value is zero; the motor then never enables.
  bool begin();

  /// steps_per_rev and microsteps from CONFIGURE_JOINT. Only while disabled.
  /// false: enabled, or a value is out of range.
  bool setResolution(uint32_t steps_per_rev, uint32_t microsteps);
  uint32_t stepsPerRev() const { return config_.steps_per_rev; }
  uint32_t microsteps() const { return config_.microsteps; }
  /// Steps (microsteps) per radian of the motor shaft.
  float stepsPerRad() const { return steps_per_rad_; }

  // IMotor
  void enable() override;
  void disable() override;
  bool enabled() const override { return enabled_; }
  void setOutput(float u) override;
  MotorCapabilities capabilities() const override;

 private:
  void updateScale();
  void writeEnable(bool on);
  void writeDir(bool forward);
  void setCompare(uint32_t value);
  /// Stop the pulses after the one running, if any.
  void standStill();

  StepDirConfig config_;
  HardwareTimer timer_;
  TIM_TypeDef* tim_ = nullptr;
  uint32_t ll_channel_ = 0;  // LL_TIM_CHANNEL_CHx
  uint32_t channel_ = 0;     // 1..4
  PinName dir_pin_ = NC;
  PinName en_pin_ = NC;
  uint32_t tick_hz_ = kTimerHz;
  bool ready_ = false;
  float steps_per_rad_ = 0.0f;
  /// The pulse width and the shortest half-period, in timer ticks.
  uint32_t min_half_ticks_ = 1;

  // Under the board lock (or in the control interrupt).
  bool enabled_ = false;
  bool running_ = false;  // the counter is making pulses at the commanded rate
  bool forward_ = true;   // the level DIR shows now
};

}  // namespace stm32
}  // namespace robosim
