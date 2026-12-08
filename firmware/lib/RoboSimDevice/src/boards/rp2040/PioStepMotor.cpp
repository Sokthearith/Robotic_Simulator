// The native builds compile every library source: this file is empty there.
#if defined(ARDUINO_ARCH_RP2040)

#include "PioStepMotor.h"

#include <hardware/clocks.h>
#include <hardware/gpio.h>
#include <hardware/pio.h>

#include "../../channel/Types.h"
#include "../../compat.h"
#include "PioAlloc.h"
#include "step_generator.pio.h"  // generated from step_generator.pio at build time

namespace robosim {
namespace rp2040 {

namespace {

// The program's timing (step_generator.pio): period = kFixedCycles + kPassCycles × W.
constexpr float kHighCycles = 257.0f;  // STEP high: 1 + 32 × 8
constexpr float kLowFixedCycles = 9.0f;  // STEP low: kLowFixedCycles + kPassCycles × W
constexpr float kFixedCycles = kHighCycles + kLowFixedCycles;
constexpr float kPassCycles = 6.0f;
constexpr uint32_t kMinWord = 2;  // 0 means "stand still"; keep clear of it
constexpr uint32_t kTxFifoDepth = 8;  // TX joined
constexpr int kNumGpio = 30;  // GP0..GP29

PioProgramSlots g_program_slots;

float ceilPositive(float x) {
  const float t = static_cast<float>(static_cast<uint32_t>(x));
  return t < x ? t + 1.0f : t;
}

bool validPin(int pin) { return pin >= 0 && pin < kNumGpio; }

}  // namespace

PioStepMotor::PioStepMotor(const PioStepConfig& config) : config_(config) { updateScale(); }

void PioStepMotor::updateScale() {
  steps_per_rad_ = static_cast<float>(config_.steps_per_rev) *
                   static_cast<float>(config_.microsteps) / kTwoPi;
}

bool PioStepMotor::begin() {
  if (ready_) {
    return true;
  }
  enabled_.store(false);
  if (!validPin(config_.step_pin) || !validPin(config_.dir_pin) ||
      config_.step_pin == config_.dir_pin || config_.en_pin >= kNumGpio ||
      config_.max_step_rate == 0 || config_.steps_per_rev == 0 || config_.microsteps == 0 ||
      !(config_.pulse_us > 0.0f)) {
    return false;
  }

  // EN first: the driver stays unpowered (SAFETY.md rule 1). The output latch
  // is set before the pin becomes an output, so it never shows the other level.
  if (config_.en_pin >= 0) {
    const uint en = static_cast<uint>(config_.en_pin);
    gpio_init(en);
    gpio_put(en, !config_.en_active_high);
    gpio_set_dir(en, GPIO_OUT);
    gpio_put(en, !config_.en_active_high);
    en_ready_ = true;
  }

  // The state machine's clock: slow enough that 257 cycles are >= pulse_us.
  const float sys_hz = static_cast<float>(clock_get_hz(clk_sys));
  float div = ceilPositive(config_.pulse_us * 1e-6f * sys_hz / kHighCycles);
  if (div < 1.0f) {
    div = 1.0f;
  }
  if (div > 65535.0f) {
    return false;
  }
  sm_hz_ = sys_hz / div;

  // The fastest command: no faster than max_step_rate, and a low time of at
  // least the DIR setup time and the pulse width (drivers want both).
  float low_min = static_cast<float>(config_.dir_setup_us) * 1e-6f * sm_hz_;
  if (low_min < kHighCycles) {
    low_min = kHighCycles;
  }
  float w_low = ceilPositive((low_min - kLowFixedCycles) / kPassCycles);
  if (w_low < static_cast<float>(kMinWord)) {
    w_low = static_cast<float>(kMinWord);
  }
  const float period_at_max = sm_hz_ / static_cast<float>(config_.max_step_rate);
  if (kFixedCycles + kPassCycles * w_low > period_at_max) {
    return false;  // max_step_rate is out of reach with this pulse and setup time
  }
  const float w_rate = ceilPositive((period_at_max - kFixedCycles) / kPassCycles);
  min_word_ = static_cast<uint32_t>(w_rate > w_low ? w_rate : w_low);
  max_word_ = static_cast<uint32_t>((sm_hz_ / kMinStepRate - kFixedCycles) / kPassCycles);
  if (max_word_ < min_word_ + 2) {
    return false;
  }

  if (!claimPioStateMachine(step_generator_program, g_program_slots, &pio_, &sm_, &offset_)) {
    return false;
  }
  pio_sm_config c = step_generator_program_get_default_config(offset_);
  sm_config_set_sideset_pins(&c, static_cast<uint>(config_.step_pin));
  sm_config_set_out_pins(&c, static_cast<uint>(config_.dir_pin), 1);  // MOV PINS → DIR
  sm_config_set_mov_status(&c, STATUS_TX_LESSTHAN, 1);  // all ones while TX is empty
  sm_config_set_out_shift(&c, true, false, 32);  // OSR is never shifted; no autopull
  sm_config_set_fifo_join(&c, PIO_FIFO_JOIN_TX);  // 8 words: room for "0, then the new rate"
  sm_config_set_clkdiv_int_frac(&c, static_cast<uint16_t>(div), 0);  // integer: no jitter
  pio_sm_init(pio_, sm_, offset_ + step_generator_offset_idle, &c);

  // STEP low and DIR forward on the state machine's outputs, then make them
  // outputs, then hand the pins to the PIO: no glitch on either.
  const uint step = static_cast<uint>(config_.step_pin);
  const uint dir = static_cast<uint>(config_.dir_pin);
  const uint32_t mask = (1u << step) | (1u << dir);
  dir_level_ = !config_.dir_invert;  // the DIR level that means forward (as command())
  pio_sm_set_pins_with_mask(pio_, sm_, dir_level_ ? (1u << dir) : 0u, mask);
  pio_sm_set_pindirs_with_mask(pio_, sm_, mask, mask);
  pio_gpio_init(pio_, step);
  pio_gpio_init(pio_, dir);

  last_word_ = 0;
  pio_sm_set_enabled(pio_, sm_, true);  // waits at `idle` for a command
  ready_ = true;
  return true;
}

bool PioStepMotor::setResolution(uint32_t steps_per_rev, uint32_t microsteps) {
  if (enabled() || steps_per_rev == 0 || microsteps == 0) {
    return false;
  }
  config_.steps_per_rev = steps_per_rev;
  config_.microsteps = microsteps;
  updateScale();
  return true;
}

void PioStepMotor::writeEnable(bool on) {
  if (en_ready_) {
    gpio_put(static_cast<uint>(config_.en_pin), on == config_.en_active_high);
  }
}

void PioStepMotor::enable() {
  if (!ready_) {
    return;  // begin() failed: never power a driver we can't step or stop
  }
  // The state machine is at `idle` (begin() or disable() left it there).
  writeEnable(true);
  enabled_.store(true);
}

void PioStepMotor::disable() {
  // Order matters: no new edges, then the driver off, then STEP low.
  enabled_.store(false);
  if (ready_) {
    pio_sm_set_enabled(pio_, sm_, false);
  }
  writeEnable(false);
  if (ready_) {
    pio_sm_clear_fifos(pio_, sm_);
    pio_sm_set_pins_with_mask(pio_, sm_, 0u, 1u << static_cast<uint>(config_.step_pin));
    pio_sm_restart(pio_, sm_);
    pio_sm_exec(pio_, sm_, pio_encode_jmp(offset_ + step_generator_offset_idle));
    pio_sm_set_enabled(pio_, sm_, true);
  }
  last_word_ = 0;
}

uint32_t PioStepMotor::command(float rate, bool forward) const {
  const uint32_t dir = (forward != config_.dir_invert) ? 1u : 0u;
  const float passes = (sm_hz_ / rate - kFixedCycles) / kPassCycles;
  // The nearest word whose bit 0 is the DIR level (the word is both).
  long k = lround((passes - static_cast<float>(dir)) * 0.5f);
  if (k < 0) {
    k = 0;
  }
  uint32_t word = 2u * static_cast<uint32_t>(k) + dir;
  if (word < min_word_) {
    word = min_word_ + ((min_word_ ^ dir) & 1u);
  } else if (word > max_word_) {
    word = max_word_ - ((max_word_ ^ dir) & 1u);
  }
  return word;
}

bool PioStepMotor::send(uint32_t word) {
  if (word == last_word_) {
    return true;
  }
  const bool reverse = word != 0 && ((word & 1u) != 0) != dir_level_;
  const uint32_t needed = reverse ? 2u : 1u;
  if (kTxFifoDepth - pio_sm_get_tx_fifo_level(pio_, sm_) < needed) {
    return false;
  }
  if (reverse) {
    pio_sm_put(pio_, sm_, 0u);  // stand still first: DIR then changes from standstill
  }
  pio_sm_put(pio_, sm_, word);
  last_word_ = word;
  if (word != 0) {
    dir_level_ = (word & 1u) != 0;
  }
  return true;
}

void PioStepMotor::setOutput(float u) {
  if (!enabled()) {
    return;
  }
  const float max = capabilities().max_output;
  if (!isfinite(u)) {
    u = 0.0f;
  }
  u = u > max ? max : (u < -max ? -max : u);
  const float rate = fabs(u) * steps_per_rad_;  // steps/s
  send(rate >= kMinStepRate ? command(rate, u > 0.0f) : 0u);
}

MotorCapabilities PioStepMotor::capabilities() const {
  MotorCapabilities caps;
  caps.max_output =
      steps_per_rad_ > 0.0f ? static_cast<float>(config_.max_step_rate) / steps_per_rad_ : 0.0f;
  caps.velocity_output = true;
  caps.current_sense = false;
  return caps;
}

}  // namespace rp2040
}  // namespace robosim

#endif  // ARDUINO_ARCH_RP2040
