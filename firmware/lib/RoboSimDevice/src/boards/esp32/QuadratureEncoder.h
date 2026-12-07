// QuadratureEncoder: IEncoder for an A/B incremental encoder on the ESP32's
// pulse counter, PCNT (HARDWARE_ABSTRACTION.md §6), through ESP-IDF's
// `driver/pulse_cnt.h`.
//
// - x4 decoding: two PCNT channels count every edge of A and of B, so `cpr`
//   is counts per revolution after x4 (a 1000-line encoder → cpr 4000).
// - Overflow: the hardware counter is 16 bits. The driver accumulates it
//   (`accum_count`, with watch points at both limits) into a 32-bit count,
//   and update() extends that to 64 bits: it never overflows in practice.
// - A glitch filter drops pulses shorter than `glitch_ns` (noise from the
//   motor wiring).
// - position() = counts × 2π / cpr (rad at the shaft the encoder is on).
//   Not zeroed: SET_ZERO is applied by the Channel (SAFETY.md rule 8).
// - velocity(): the count difference per tick, through a first-order
//   low-pass filter of time constant `velocity_tau_s`.
// - healthy(): false if begin() failed, or a tick saw an implausible jump
//   (more than `max_rev_per_s` revolutions per second, a noisy or
//   miswired encoder). It stays false until the board restarts: the Channel
//   latches ENCODER and the cause needs looking at. A quadrature encoder with
//   a broken wire just stops counting; the Channel's following-error check
//   catches that as soon as the motor moves.
//
// Threading: update(), position(), velocity() and healthy() run in the control
// task, under the board lock (Channel::update). setCpr() runs in poll() under
// the same lock (CONFIGURE_JOINT).
#pragma once

#if !defined(ESP_PLATFORM)
#error "boards/esp32 builds only for an ESP32 (PlatformIO env esp32_placeholder)"
#endif

#include <driver/pulse_cnt.h>
#include <stdint.h>

#include "../../channel/IEncoder.h"

namespace robosim {
namespace esp32 {

/// The board's values come from the application (board_config.h); begin()
/// refuses a zero cpr or max_rev_per_s.
struct QuadratureConfig {
  int pin_a = -1;
  int pin_b = -1;
  /// Counts per revolution after x4 decoding.
  uint32_t cpr = 0;
  /// Swap the counting direction (A and B the other way round).
  bool invert = false;
  /// Turn on the internal pull-ups (open-collector encoder outputs).
  bool pullups = false;
  /// Pulses shorter than this are ignored (ns, at most about 12,700; 0: no filter).
  uint32_t glitch_ns = 0;
  /// Faster than this (rev/s) is an implausible jump → unhealthy.
  float max_rev_per_s = 0.0f;
  /// Velocity filter time constant (s).
  float velocity_tau_s = 0.005f;
};

class QuadratureEncoder : public IEncoder {
 public:
  /// The PCNT unit's limits: the 16-bit counter's range.
  static constexpr int kHighLimit = 32767;
  static constexpr int kLowLimit = -32768;

  explicit QuadratureEncoder(const QuadratureConfig& config) : config_(config) {}
  QuadratureEncoder(const QuadratureEncoder&) = delete;
  QuadratureEncoder& operator=(const QuadratureEncoder&) = delete;

  /// cpr from CONFIGURE_JOINT (> 0). The count stays; position() is rescaled.
  bool setCpr(uint32_t cpr);
  uint32_t cpr() const { return config_.cpr; }
  /// The 64-bit count (x4), signed by direction.
  int64_t counts() const { return counts_; }

  // IEncoder
  bool begin() override;
  void update(float dt) override;
  int32_t readCounts() const override { return static_cast<int32_t>(counts_); }
  float position() const override;
  float velocity() const override { return velocity_; }
  bool healthy() const override { return ready_ && !jumped_; }

 private:
  bool readRaw(int* out) const;

  QuadratureConfig config_;
  pcnt_unit_handle_t unit_ = nullptr;
  pcnt_channel_handle_t chan_a_ = nullptr;
  pcnt_channel_handle_t chan_b_ = nullptr;
  bool ready_ = false;
  bool jumped_ = false;
  int last_raw_ = 0;      // the driver's 32-bit count at the last update()
  int64_t counts_ = 0;    // extended to 64 bits, sign as configured
  float velocity_ = 0.0f;
};

}  // namespace esp32
}  // namespace robosim
