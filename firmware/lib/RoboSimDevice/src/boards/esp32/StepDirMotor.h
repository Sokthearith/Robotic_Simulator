// StepDirMotor: IMotor for a step/dir stepper driver on an ESP32
// (HARDWARE_ABSTRACTION.md §6). With an encoder on the shaft it is a
// closed-loop stepper: the Channel's controller output is a speed, which this
// driver turns into a step rate.
//
// setOutput(u): `u` is a velocity in rad/s at the motor shaft
// (MotorCapabilities::velocity_output, as SimMotor), clamped to
// ±max_output = max_step_rate / steps_per_rad. The step rate is
// u × steps_per_rev × microsteps / 2π steps/s.
//
// Pulse generation: one general-purpose hardware timer (GPTimer, 10 MHz) and
// its alarm interrupt. Each alarm makes one edge and programs the next alarm
// as an absolute count, so the period doesn't drift with interrupt latency.
// Why a timer interrupt and not LEDC or RMT:
// - the rate changes 1000 times a second; LEDC can't change frequency
//   glitch-free over this range (hundreds of kHz down to fractions of a Hz),
//   and RMT would need its item memory rewritten while it loops;
// - the interrupt decides each edge, so the DIR setup time and "stop now"
//   are exact, and it counts the steps it made (stepCount()).
// The cost is two short interrupts per step (at 20 kHz, 40,000 a second) on
// the core that called begin(), and one every 1 ms while standing still, so a
// new speed starts within 1 ms.
//
// Safety:
// - begin() drives EN inactive before the pin becomes an output, and STEP low.
//   Between reset and begin() the pins float: the board needs a resistor that
//   holds EN at its inactive level (SAFETY.md rule 1).
// - disable() drives EN inactive and stops the pulses at once; setOutput() is
//   ignored until enable().
// - DIR changes only while STEP is low, and the next rising edge comes at least
//   one half-period later, never sooner than `dir_setup_us`.
#pragma once

#if !defined(ESP_PLATFORM)
#error "boards/esp32 builds only for an ESP32 (PlatformIO env esp32_placeholder)"
#endif

#include <driver/gptimer.h>
#include <stdint.h>

#include <atomic>

#include "../../channel/IMotor.h"

namespace robosim {
namespace esp32 {

/// The board's values come from the application (board_config.h). The
/// defaults here are deliberately unusable where a part's datasheet must
/// decide: begin() refuses a zero rate or resolution.
struct StepDirConfig {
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
  /// The step timer's resolution (Hz).
  static constexpr uint32_t kTimerHz = 10000000;

  explicit StepDirMotor(const StepDirConfig& config);
  StepDirMotor(const StepDirMotor&) = delete;
  StepDirMotor& operator=(const StepDirMotor&) = delete;

  /// Pins to a safe state (EN inactive, STEP low), then the step timer.
  /// Call it first in setup(). false: a pin is missing or the timer failed;
  /// the motor then never enables.
  bool begin();

  /// steps_per_rev and microsteps from CONFIGURE_JOINT. Only while disabled.
  /// false: disabled is false, or a value is out of range.
  bool setResolution(uint32_t steps_per_rev, uint32_t microsteps);
  uint32_t stepsPerRev() const { return config_.steps_per_rev; }
  uint32_t microsteps() const { return config_.microsteps; }
  /// Steps (microsteps) per radian of the motor shaft.
  float stepsPerRad() const { return steps_per_rad_; }
  /// Steps made since begin(), signed by direction (diagnostics).
  int32_t stepCount() const { return steps_.load(std::memory_order_relaxed); }

  // IMotor
  void enable() override;
  void disable() override;
  bool enabled() const override { return enabled_.load(std::memory_order_relaxed); }
  void setOutput(float u) override;
  MotorCapabilities capabilities() const override;

 private:
  static bool onAlarm(gptimer_handle_t timer, const gptimer_alarm_event_data_t* event,
                      void* self);
  bool alarm(gptimer_handle_t timer, uint64_t now, uint64_t count);
  void updateScale();
  void writeEnable(bool on);

  StepDirConfig config_;
  gptimer_handle_t timer_ = nullptr;
  bool ready_ = false;
  float steps_per_rad_ = 0.0f;
  uint32_t min_half_ticks_ = 1;

  // Shared with the interrupt.
  std::atomic<bool> enabled_{false};
  /// The commanded half-period in timer ticks, signed by direction; 0 = stand still.
  std::atomic<int32_t> half_ticks_{0};
  std::atomic<int32_t> steps_{0};

  // The interrupt's own state.
  bool step_high_ = false;
  bool forward_ = true;
  uint64_t last_edge_ = 0;
};

}  // namespace esp32
}  // namespace robosim
