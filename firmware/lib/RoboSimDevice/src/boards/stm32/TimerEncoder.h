// TimerEncoder: IEncoder for an A/B incremental encoder on an STM32 timer in
// encoder mode (HARDWARE_ABSTRACTION.md §6), the STM32 twin of
// boards/esp32/QuadratureEncoder.
//
// - x4 decoding in hardware: the timer counts every edge of A (TI1) and of
//   B (TI2) up or down, so `cpr` is counts per revolution after x4 (a
//   1000-line encoder → cpr 4000). A must be the timer's channel 1 and B its
//   channel 2 (e.g. TIM3: PB4 and PB5 on an F446).
// - Any timer with encoder mode: the counter is used as 16 bits (ARR 0xFFFF)
//   even on the 32-bit TIM2/TIM5, so TIM3/TIM4 work the same. update() reads
//   it once per control tick and adds the signed 16-bit difference to a
//   64-bit count, which never overflows in practice. That is right as long as
//   the shaft moves less than 32,767 counts between two ticks (32.8 million
//   counts/s at 1 kHz); anything near that is caught by `max_rev_per_s` first.
// - The timer's input filter drops pulses shorter than about `filter`
//   (noise from the motor wiring). No interrupt is used.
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
// interrupt (Channel::update). setCpr() runs in poll() under the board lock
// (CONFIGURE_JOINT), which masks that interrupt.
#pragma once

#if !defined(ARDUINO_ARCH_STM32)
#error "boards/stm32 builds only for an STM32 with stm32duino (PlatformIO env stm32_nucleo_f446re)"
#endif

#include <Arduino.h>
#include <HardwareTimer.h>
#include <stdint.h>

#include "../../channel/IEncoder.h"

namespace robosim {
namespace stm32 {

/// The board's values come from the application (board_config.h); begin()
/// refuses a zero cpr or max_rev_per_s.
struct TimerEncoderConfig {
  int pin_a = -1;  ///< the timer's channel 1
  int pin_b = -1;  ///< the same timer's channel 2
  /// Counts per revolution after x4 decoding.
  uint32_t cpr = 0;
  /// Swap the counting direction (A and B the other way round).
  bool invert = false;
  /// Turn on the internal pull-ups (open-collector encoder outputs).
  bool pullups = false;
  /// The timer's input filter, an LL_TIM_IC_FILTER_* value. With a 90 MHz
  /// timer clock, LL_TIM_IC_FILTER_FDIV8_N8 ignores pulses under about 0.7 µs.
  uint32_t filter = LL_TIM_IC_FILTER_FDIV1;
  /// Faster than this (rev/s) is an implausible jump → unhealthy.
  float max_rev_per_s = 0.0f;
  /// Velocity filter time constant (s).
  float velocity_tau_s = 0.005f;
};

class TimerEncoder : public IEncoder {
 public:
  explicit TimerEncoder(const TimerEncoderConfig& config) : config_(config) {}
  TimerEncoder(const TimerEncoder&) = delete;
  TimerEncoder& operator=(const TimerEncoder&) = delete;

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
  TimerEncoderConfig config_;
  HardwareTimer timer_;
  TIM_TypeDef* tim_ = nullptr;
  bool ready_ = false;
  bool jumped_ = false;
  uint16_t last_raw_ = 0;  // the 16-bit counter at the last update()
  int64_t counts_ = 0;     // extended to 64 bits, sign as configured
  float velocity_ = 0.0f;
};

}  // namespace stm32
}  // namespace robosim
