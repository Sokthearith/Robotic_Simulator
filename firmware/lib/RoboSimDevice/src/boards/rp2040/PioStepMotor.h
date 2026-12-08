// PioStepMotor: IMotor for a step/dir stepper driver on an RP2040
// (HARDWARE_ABSTRACTION.md §6). With an encoder on the shaft it is a
// closed-loop stepper: the Channel's controller output is a speed, which this
// driver turns into a step rate. Same contract as the ESP32's StepDirMotor.
//
// setOutput(u): `u` is a velocity in rad/s at the motor shaft
// (MotorCapabilities::velocity_output, as SimMotor), clamped to
// ±max_output = max_step_rate / steps_per_rad. The step rate is
// u × steps_per_rev × microsteps / 2π steps/s; below kMinStepRate (0.5 steps/s)
// the motor stands still.
//
// Pulse generation: one PIO state machine runs step_generator.pio. The CPU
// only writes a new rate (one FIFO word) when setOutput() changes it; the
// state machine makes every edge on its own, so stepping costs no interrupt
// and no CPU time, at any rate. The program's timing:
// - STEP is high for 257 state-machine cycles. The clock divider (an integer,
//   so no jitter) is the smallest that makes this at least `pulse_us`; with
//   divider 1 it is 257 system clocks, 1.93 µs at 133 MHz, the shortest pulse.
// - The low time is set in steps of 6 cycles (45 ns at 133 MHz, divider 1);
//   bit 0 of the command is also DIR, so a period is within 6 cycles of exact.
// - A new rate doesn't restart the step under way: the next step comes after
//   the old wait or after one new period, whichever is first (see the .pio).
//   So speeding up takes effect within one new period, slowing down from the
//   next step; a 0 (stand still) takes effect at once.
// The ESP32 driver instead checks the rate every 1 ms from a timer interrupt
// and counts the time already waited; for steady rates both give the same
// steps, and for changes both react within about one new step period.
// Not provided, unlike the ESP32 driver: a step counter (the state machine
// doesn't count; the encoder is the position sensor).
//
// Safety:
// - begin() drives EN inactive before the pin becomes an output, and STEP low.
//   Between reset and begin() the RP2040's pins are inputs with a weak
//   pull-down (~50 kΩ): for an active-low EN the board needs a pull-up
//   (4.7–10 kΩ to 3.3 V) that keeps the driver off (SAFETY.md rule 1).
// - The motor starts disabled; setOutput() is ignored until enable().
// - disable() stops the state machine (no new edge), drives EN inactive, then
//   STEP low, and leaves the state machine waiting for a command.
// - DIR changes only while STEP is low, at least one whole low time before the
//   next rising edge, and that low time is never shorter than `dir_setup_us`.
//   A reversal always starts from standstill (the CPU sends 0 first).
//
// Threading: every method runs under the board lock (the Channel calls them
// from controlTick() on core 1 and from poll() on core 0).
#pragma once

#if !defined(ARDUINO_ARCH_RP2040)
#error "boards/rp2040 builds only for an RP2040 (PlatformIO env rp2040_pico)"
#endif

#include <hardware/pio.h>
#include <stdint.h>

#include <atomic>

#include "../../channel/IMotor.h"

namespace robosim {
namespace rp2040 {

/// The board's values come from the application (board_config.h). The
/// defaults here are deliberately unusable where a part's datasheet must
/// decide: begin() refuses a zero rate, resolution or pulse width.
struct PioStepConfig {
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
  /// The driver's DIR-to-STEP setup time (µs). The low time before a step is
  /// never below it.
  uint32_t dir_setup_us = 0;
  /// The driver's minimum STEP high (and low) time (µs), e.g. 1 for an A4988,
  /// 2 for a DRV8825. The pulse is at least this long, and at least 257
  /// system clock cycles.
  float pulse_us = 0.0f;
  /// Full steps per motor revolution (1.8° → 200).
  uint32_t steps_per_rev = 0;
  /// Microsteps per full step, as set on the driver (pins or jumpers).
  uint32_t microsteps = 0;
};

class PioStepMotor : public IMotor {
 public:
  /// Below this rate (steps/s) the motor is commanded to stand still.
  static constexpr float kMinStepRate = 0.5f;

  explicit PioStepMotor(const PioStepConfig& config);
  PioStepMotor(const PioStepMotor&) = delete;
  PioStepMotor& operator=(const PioStepMotor&) = delete;

  /// Pins to a safe state (EN inactive, STEP low), then the state machine.
  /// Call it first in setup(), on core 0. false: a pin or value is missing,
  /// `max_step_rate` can't be reached with `pulse_us` and `dir_setup_us`, or no
  /// PIO state machine is free; the motor then never enables.
  bool begin();

  /// steps_per_rev and microsteps from CONFIGURE_JOINT. Only while disabled.
  /// false: enabled, or a value is out of range.
  bool setResolution(uint32_t steps_per_rev, uint32_t microsteps);
  uint32_t stepsPerRev() const { return config_.steps_per_rev; }
  uint32_t microsteps() const { return config_.microsteps; }
  /// Steps (microsteps) per radian of the motor shaft.
  float stepsPerRad() const { return steps_per_rad_; }

  /// Where begin() put the state machine (diagnostics): PIO block 0 or 1, and
  /// the state machine 0..3; -1 before begin().
  int pioIndex() const { return ready_ ? static_cast<int>(pio_get_index(pio_)) : -1; }
  int stateMachine() const { return ready_ ? static_cast<int>(sm_) : -1; }

  // IMotor
  void enable() override;
  void disable() override;
  bool enabled() const override { return enabled_.load(std::memory_order_relaxed); }
  void setOutput(float u) override;
  MotorCapabilities capabilities() const override;

 private:
  void updateScale();
  void writeEnable(bool on);
  /// The command word for a step rate (steps/s, > 0) and direction.
  uint32_t command(float rate, bool forward) const;
  /// Queue the command words, 0 first when the direction changes. false: the
  /// FIFO had no room (nothing sent; the next setOutput() tries again).
  bool send(uint32_t word);

  PioStepConfig config_;
  float steps_per_rad_ = 0.0f;
  bool ready_ = false;
  bool en_ready_ = false;
  std::atomic<bool> enabled_{false};

  PIO pio_ = nullptr;
  uint sm_ = 0;
  uint offset_ = 0;
  float sm_hz_ = 0.0f;      ///< the state machine's clock (Hz)
  uint32_t min_word_ = 0;   ///< the fastest command: max rate, pulse and setup time
  uint32_t max_word_ = 0;   ///< the slowest command: kMinStepRate
  uint32_t last_word_ = 0;  ///< the last command written (0: standing still)
  bool dir_level_ = false;  ///< the DIR pin's level: that of the last non-zero command
};

}  // namespace rp2040
}  // namespace robosim
