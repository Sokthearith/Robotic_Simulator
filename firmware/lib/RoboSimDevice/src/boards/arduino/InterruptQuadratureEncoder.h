// InterruptQuadratureEncoder: IEncoder for an A/B incremental encoder on two
// external-interrupt pins (HARDWARE_ABSTRACTION.md §6), with attachInterrupt().
//
// - x4 decoding: both pins interrupt on CHANGE, and each edge looks up the
//   step in a 16-entry table indexed by the previous and the new A/B levels
//   (+1, -1, 0). So `cpr` is counts per revolution after x4 (an encoder of 11
//   pulses per channel per turn → cpr 44). A transition where both levels
//   changed (an edge missed: too fast, or noise) counts 0 and is counted in
//   invalidTransitions().
// - Pins: both must be interrupt pins (digitalPinToInterrupt()). Arduino
//   Mega 2560: 2, 3, 18, 19, 20, 21 (INT4, INT5, INT3, INT2, INT1, INT0);
//   20 and 21 are also I²C. Uno: 2 and 3 only, so one encoder. begin()
//   refuses any other pin. At most kMaxEncoders encoders per program.
// - The count is a volatile int32_t written only by the interrupt. update()
//   copies it with interrupts off (a 32-bit read isn't atomic on an 8-bit
//   AVR), and takes the difference since the last copy, so the int32_t
//   wrapping (after 2^31 counts) never shows.
// - position() = counts × 2π / cpr (rad at the shaft the cpr counts for).
//   Not zeroed: SET_ZERO is applied by the Channel (SAFETY.md rule 8).
// - velocity(): the count difference per tick, through a first-order low-pass
//   filter of time constant `velocity_tau_s`. With a few counts per tick the
//   raw difference is coarse (1 count per 1 ms tick at cpr 1320 is 4.8 rad/s),
//   so the filter matters more than on a high-resolution encoder.
// - healthy(): false if begin() failed, or a tick saw an implausible jump
//   (more than `max_rev_per_s` revolutions per second). It stays false until
//   the board restarts: the Channel latches ENCODER. A broken encoder wire
//   just stops the count; the following-error check catches that.
//
// Interrupt cost on a 16 MHz AVR: one edge is about 5 µs (attachInterrupt's
// dispatch plus the table step; an estimate from the instruction counts, not
// yet measured on a board: docs/boards/arduino-mega2560.md). Two encoders at
// 7,000 edges/s each would take about 7 % of the CPU.
//
// Threading: the edge interrupts write only the count; update(), position(),
// velocity() and healthy() run in the control tick; setCpr() in poll() under
// the board lock (CONFIGURE_JOINT).
#pragma once

#if !defined(ARDUINO)
#error "boards/arduino needs the Arduino core (PlatformIO env arduino_mega2560)"
#endif

#include <stdint.h>

#include "../../channel/IEncoder.h"

namespace robosim {
namespace arduino {

/// The board's values come from the application (board_config.h); begin()
/// refuses a zero cpr or max_rev_per_s.
struct InterruptQuadratureConfig {
  int pin_a = -1;
  int pin_b = -1;
  /// Counts per revolution after x4 decoding, at the shaft the position is for.
  uint32_t cpr = 0;
  /// Swap the counting direction (A and B the other way round).
  bool invert = false;
  /// INPUT_PULLUP instead of INPUT (open-collector outputs).
  bool pullups = false;
  /// Faster than this (rev/s) is an implausible jump → unhealthy.
  float max_rev_per_s = 0.0f;
  /// Velocity filter time constant (s).
  float velocity_tau_s = 0.01f;
};

class InterruptQuadratureEncoder : public IEncoder {
 public:
  /// Encoders one program can have: 3 use the Mega's 6 interrupt pins.
  static constexpr uint8_t kMaxEncoders = 3;
  static constexpr uint32_t kMaxCpr = 1UL << 24;

  explicit InterruptQuadratureEncoder(const InterruptQuadratureConfig& config)
      : config_(config) {}
  InterruptQuadratureEncoder(const InterruptQuadratureEncoder&) = delete;
  InterruptQuadratureEncoder& operator=(const InterruptQuadratureEncoder&) = delete;

  /// cpr from CONFIGURE_JOINT (1 .. kMaxCpr). The count stays; position() is rescaled.
  bool setCpr(uint32_t cpr);
  uint32_t cpr() const { return config_.cpr; }
  /// The count as of the last update() (x4), signed by direction.
  int32_t counts() const { return counts_; }
  /// Transitions with both A and B changed (an edge missed), since begin().
  uint16_t invalidTransitions() const;

  /// The edge interrupt's work. Called by the trampolines only: don't call it.
  void onEdge();

  // IEncoder
  bool begin() override;
  void update(float dt) override;
  int32_t readCounts() const override { return counts_; }
  float position() const override;
  float velocity() const override { return velocity_; }
  bool healthy() const override { return ready_ && !jumped_; }

 private:
  uint8_t readAB() const;
  int32_t rawCount() const;

  InterruptQuadratureConfig config_;
  bool ready_ = false;
  bool jumped_ = false;

#if defined(__AVR__)
  // Direct port reads in the interrupt (digitalRead() costs ~4 µs on AVR).
  volatile uint8_t* in_a_ = nullptr;
  volatile uint8_t* in_b_ = nullptr;
  uint8_t mask_a_ = 0;
  uint8_t mask_b_ = 0;
#endif

  // Written by the edge interrupt.
  volatile int32_t raw_ = 0;
  volatile uint8_t state_ = 0;  // the last A/B levels: (A << 1) | B
  volatile uint16_t invalid_ = 0;

  // The control tick's own state.
  int32_t last_raw_ = 0;
  int32_t counts_ = 0;
  float velocity_ = 0.0f;
  // Factors computed when dt or the settings change, not every tick.
  float rad_per_count_ = 0.0f;
  float dt_ = 0.0f;
  float max_counts_ = 0.0f;
  float count_to_velocity_ = 0.0f;
  float alpha_ = 0.0f;
};

}  // namespace arduino
}  // namespace robosim
