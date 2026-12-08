// The native builds compile every library source: this file is empty there.
#if defined(ARDUINO_ARCH_RP2040)

#include "PioQuadratureEncoder.h"

#include <hardware/gpio.h>
#include <hardware/pio.h>

#include "../../channel/Types.h"
#include "../../compat.h"
#include "PioAlloc.h"
#include "quadrature_encoder.pio.h"  // generated from quadrature_encoder.pio at build time

namespace robosim {
namespace rp2040 {

namespace {

constexpr int kNumGpio = 30;  // GP0..GP29
/// How long readRaw() waits for a fresh count. The program pushes one every
/// ≤ 10 cycles; this many polls is several microseconds.
constexpr uint32_t kMaxPolls = 1000;

PioProgramSlots g_program_slots;

}  // namespace

bool PioQuadratureEncoder::begin() {
  if (ready_) {
    return true;
  }
  if (config_.pin_a < 0 || config_.pin_a + 1 >= kNumGpio || config_.pin_b != config_.pin_a + 1 ||
      config_.cpr == 0 || !(config_.max_rev_per_s > 0.0f)) {
    return false;
  }
  // The program uses computed jumps from address 0 (.origin 0): only a block
  // whose first 24 instructions are free can take it.
  if (!claimPioStateMachine(quadrature_encoder_program, g_program_slots, &pio_, &sm_, &offset_)) {
    return false;
  }

  const uint a = static_cast<uint>(config_.pin_a);
  pio_sm_set_consecutive_pindirs(pio_, sm_, a, 2, false);  // both inputs
  pio_gpio_init(pio_, a);
  pio_gpio_init(pio_, a + 1);
  if (config_.pullups) {
    gpio_pull_up(a);
    gpio_pull_up(a + 1);
  } else {
    gpio_disable_pulls(a);
    gpio_disable_pulls(a + 1);
  }

  pio_sm_config c = quadrature_encoder_program_get_default_config(offset_);
  sm_config_set_in_pins(&c, a);   // IN PINS, 2 reads A (bit 0) and B (bit 1)
  sm_config_set_jmp_pin(&c, a);
  sm_config_set_in_shift(&c, false, false, 32);  // shift left, no autopush
  sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_NONE);
  sm_config_set_clkdiv_int_frac(&c, 1, 0);  // sample as fast as the program can
  pio_sm_init(pio_, sm_, offset_, &c);
  pio_sm_set_enabled(pio_, sm_, true);

  int32_t raw = 0;
  if (!readRaw(&raw)) {
    return false;
  }
  last_raw_ = raw;
  counts_ = 0;
  velocity_ = 0.0f;
  jumped_ = false;
  ready_ = true;
  return true;
}

bool PioQuadratureEncoder::readRaw(int32_t* out) const {
  // The FIFO holds older counts (pushes are dropped while it is full): drain
  // what is there now, then take the next one, pushed after this call began.
  const uint stale = pio_sm_get_rx_fifo_level(pio_, sm_);
  for (uint i = 0; i < stale; ++i) {
    (void)pio_sm_get(pio_, sm_);
  }
  for (uint32_t polls = 0; pio_sm_is_rx_fifo_empty(pio_, sm_); ++polls) {
    if (polls >= kMaxPolls) {
      return false;
    }
  }
  *out = static_cast<int32_t>(pio_sm_get(pio_, sm_));
  return true;
}

bool PioQuadratureEncoder::setCpr(uint32_t cpr) {
  if (cpr == 0) {
    return false;
  }
  config_.cpr = cpr;
  return true;
}

void PioQuadratureEncoder::update(float dt) {
  if (!ready_ || !(dt > 0.0f)) {
    return;
  }
  int32_t raw = 0;
  if (!readRaw(&raw)) {
    jumped_ = true;  // the state machine stopped: no position any more
    return;
  }
  // Two's-complement difference: right across the 32-bit count's wrap too.
  const int32_t delta =
      static_cast<int32_t>(static_cast<uint32_t>(raw) - static_cast<uint32_t>(last_raw_));
  last_raw_ = raw;

  const float max_counts = config_.max_rev_per_s * static_cast<float>(config_.cpr) * dt + 4.0f;
  if (fabs(static_cast<float>(delta)) > max_counts) {
    jumped_ = true;
  }

  const int64_t d = config_.invert ? -static_cast<int64_t>(delta) : static_cast<int64_t>(delta);
  counts_ += d;

  const float rad_per_count = kTwoPi / static_cast<float>(config_.cpr);
  const float raw_velocity = static_cast<float>(d) * rad_per_count / dt;
  const float alpha = dt / (config_.velocity_tau_s + dt);
  velocity_ += alpha * (raw_velocity - velocity_);
}

float PioQuadratureEncoder::position() const {
  return static_cast<float>(static_cast<double>(counts_) * (2.0 * M_PI) /
                            static_cast<double>(config_.cpr));
}

}  // namespace rp2040
}  // namespace robosim

#endif  // ARDUINO_ARCH_RP2040
