// PioQuadratureEncoder: IEncoder for an A/B incremental encoder, decoded by a
// PIO state machine on an RP2040 (HARDWARE_ABSTRACTION.md §6).
//
// - The PIO program is pico-examples' quadrature_encoder.pio (BSD-3-Clause,
//   Raspberry Pi; see the .pio file). It samples A and B every ≤ 10 system
//   clocks (13 M samples/s at 133 MHz), counts every edge of both (x4) in a
//   32-bit register, and keeps pushing that count into the RX FIFO.
// - A and B must be two consecutive GPIOs: pin_b = pin_a + 1 (the program
//   reads them as one 2-bit value). begin() refuses anything else.
// - `cpr` is counts per revolution after x4 (a 1000-line encoder → cpr 4000).
// - The 32-bit count wraps; update() takes the difference since the last
//   tick (right across the wrap) and extends it to 64 bits.
// - No glitch filter, unlike the ESP32's PCNT: each input has a Schmitt
//   trigger and a 2-flop synchroniser, so keep the encoder wires short and
//   shielded, or add RC filters for long runs.
// - position() = counts × 2π / cpr (rad at the shaft the encoder is on).
//   Not zeroed: SET_ZERO is applied by the Channel (SAFETY.md rule 8).
// - velocity(): the count difference per tick, through a first-order
//   low-pass filter of time constant `velocity_tau_s`.
// - healthy(): false if begin() failed, a read timed out (the state machine
//   stopped), or a tick saw an implausible jump (more than `max_rev_per_s`
//   revolutions per second: a noisy or miswired encoder). It stays false
//   until the board restarts; the Channel latches ENCODER. A broken wire
//   just stops the count; the following-error check catches that.
//
// Threading: update(), position(), velocity() and healthy() run in
// controlTick() on core 1, under the board lock. setCpr() runs in poll() on
// core 0 under the same lock (CONFIGURE_JOINT).
#pragma once

#if !defined(ARDUINO_ARCH_RP2040)
#error "boards/rp2040 builds only for an RP2040 (PlatformIO env rp2040_pico)"
#endif

#include <hardware/pio.h>
#include <stdint.h>

#include "../../channel/IEncoder.h"

namespace robosim {
namespace rp2040 {

/// The board's values come from the application (board_config.h); begin()
/// refuses a zero cpr or max_rev_per_s.
struct PioQuadratureConfig {
  int pin_a = -1;
  int pin_b = -1;  ///< must be pin_a + 1
  /// Counts per revolution after x4 decoding.
  uint32_t cpr = 0;
  /// Swap the counting direction (A and B the other way round).
  bool invert = false;
  /// Turn on the internal pull-ups (~50 kΩ; open-collector outputs need
  /// stronger external ones, 2.2–4.7 kΩ to 3.3 V).
  bool pullups = false;
  /// Faster than this (rev/s) is an implausible jump → unhealthy.
  float max_rev_per_s = 0.0f;
  /// Velocity filter time constant (s).
  float velocity_tau_s = 0.005f;
};

class PioQuadratureEncoder : public IEncoder {
 public:
  explicit PioQuadratureEncoder(const PioQuadratureConfig& config) : config_(config) {}
  PioQuadratureEncoder(const PioQuadratureEncoder&) = delete;
  PioQuadratureEncoder& operator=(const PioQuadratureEncoder&) = delete;

  /// cpr from CONFIGURE_JOINT (> 0). The count stays; position() is rescaled.
  bool setCpr(uint32_t cpr);
  uint32_t cpr() const { return config_.cpr; }
  /// The 64-bit count (x4), signed by direction.
  int64_t counts() const { return counts_; }

  /// Where begin() put the state machine (diagnostics); -1 before begin().
  int pioIndex() const { return ready_ ? static_cast<int>(pio_get_index(pio_)) : -1; }
  int stateMachine() const { return ready_ ? static_cast<int>(sm_) : -1; }

  // IEncoder. begin() runs from Channel::begin(), which RoboSimDevice::begin()
  // calls in setup() on core 0: it loads the program and starts the state machine.
  bool begin() override;
  void update(float dt) override;
  int32_t readCounts() const override { return static_cast<int32_t>(counts_); }
  float position() const override;
  float velocity() const override { return velocity_; }
  bool healthy() const override { return ready_ && !jumped_; }

 private:
  /// The state machine's count now. false: no fresh sample came (stopped).
  bool readRaw(int32_t* out) const;

  PioQuadratureConfig config_;
  PIO pio_ = nullptr;
  uint sm_ = 0;
  uint offset_ = 0;  // always 0 (.origin 0)
  bool ready_ = false;
  bool jumped_ = false;
  int32_t last_raw_ = 0;  // the state machine's 32-bit count at the last update()
  int64_t counts_ = 0;    // extended to 64 bits, sign as configured
  float velocity_ = 0.0f;
};

}  // namespace rp2040
}  // namespace robosim
