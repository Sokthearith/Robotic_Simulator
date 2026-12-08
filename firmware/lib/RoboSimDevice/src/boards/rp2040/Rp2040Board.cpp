// The native builds compile every library source: this file is empty there.
#if defined(ARDUINO_ARCH_RP2040)

#include "Rp2040Board.h"

#include <Arduino.h>
#include <hardware/gpio.h>
#include <hardware/sync.h>
#include <hardware/timer.h>
#include <pico/platform.h>
#include <pico/unique_id.h>
#include <stdio.h>

namespace robosim {
namespace rp2040 {

namespace {
constexpr int kNumGpio = 30;  // GP0..GP29
constexpr float kAdcVolts = 3.3f;
constexpr float kAdcMax = 4095.0f;  // 12 bits

/// Keep the largest value seen. Single writer (core 1), so load + store is enough.
void storeMax(std::atomic<uint32_t>& slot, uint64_t value) {
  const uint32_t v = value > UINT32_MAX ? UINT32_MAX : static_cast<uint32_t>(value);
  if (v > slot.load(std::memory_order_relaxed)) {
    slot.store(v, std::memory_order_relaxed);
  }
}

void increment(std::atomic<uint32_t>& slot) {
  slot.store(slot.load(std::memory_order_relaxed) + 1, std::memory_order_relaxed);
}
}  // namespace

bool Rp2040Board::begin() {
  if (!mutex_ready_) {
    mutex_init(&mutex_);
    mutex_ready_ = true;
  }

  if (config_.estop_pin >= kNumGpio) {
    return false;
  }
  if (config_.estop_pin >= 0) {
    const uint pin = static_cast<uint>(config_.estop_pin);
    gpio_init(pin);  // SIO input
    gpio_set_dir(pin, GPIO_IN);
    if (config_.estop_pullup) {
      gpio_pull_up(pin);
    } else {
      gpio_disable_pulls(pin);
    }
    busy_wait_us_32(10);  // let the pull-up charge the wire before the first read
    estop_ = estopRaw();  // an E-stop pressed at power-up counts at once
    estop_clear_since_us_ = micros();
  }
  if (config_.vbus_pin >= 0) {
    if (config_.vbus_pin < 26 || config_.vbus_pin > 28) {
      return false;  // only GP26..GP28 are ADC inputs on a Pico
    }
    analogReadResolution(12);
  }

  pico_unique_board_id_t id;
  pico_get_unique_board_id(&id);
  for (int i = 0; i < PICO_UNIQUE_BOARD_ID_SIZE_BYTES && i < 8; ++i) {
    snprintf(&uid_[2 * i], 3, "%02X", id.id[i]);
  }
  return true;
}

uint64_t Rp2040Board::micros() { return time_us_64(); }

bool Rp2040Board::estopRaw() const {
  const bool high = gpio_get(static_cast<uint>(config_.estop_pin));
  return high == config_.estop_active_high;
}

bool Rp2040Board::estopActive() {
  if (config_.estop_pin < 0) {
    return false;
  }
  const uint64_t now = micros();
  if (estopRaw()) {
    // Active: report it at once, and restart the release timer.
    estop_ = true;
    estop_clear_since_us_ = now;
  } else if (estop_ && now - estop_clear_since_us_ >= config_.estop_release_ms * 1000ULL) {
    // Released, and it stayed released long enough (switch bounce, noise).
    estop_ = false;
  }
  return estop_;
}

bool Rp2040Board::vbus(double* volts) {
  if (config_.vbus_pin < 0 || volts == nullptr) {
    return false;
  }
  const int raw = analogRead(static_cast<pin_size_t>(config_.vbus_pin));
  *volts = static_cast<double>(static_cast<float>(raw) * (kAdcVolts / kAdcMax) * config_.vbus_scale);
  return true;
}

void Rp2040Board::lock() {
  if (mutex_ready_) {
    mutex_enter_blocking(&mutex_);
  }
}

void Rp2040Board::unlock() {
  if (mutex_ready_) {
    mutex_exit(&mutex_);
  }
}

bool Rp2040Board::startControlTask(ControlFn fn, void* arg) {
  if (started_.load() || fn == nullptr || !mutex_ready_) {
    return false;
  }
  control_fn_ = fn;
  control_arg_ = arg;
  started_.store(true, std::memory_order_release);  // core 1 sees fn and arg after this
  __sev();  // wake core 1 if it waits in __wfe()
  return true;
}

ControlStats Rp2040Board::controlStats() const {
  return ControlStats{ticks_.load(), overruns_.load(), max_us_.load(), max_late_us_.load()};
}

void Rp2040Board::runControlCore() {
  if (get_core_num() != 1) {
    return;
  }
  while (!started_.load(std::memory_order_acquire)) {
    __wfe();  // until startControlTask()'s __sev() (or any other event)
  }

  constexpr float kDt = static_cast<float>(kControlPeriodUs) * 1e-6f;
  uint64_t deadline = time_us_64() + kControlPeriodUs;
  for (;;) {
    // A fixed rate: each deadline is one period after the last one, so a
    // late tick doesn't shift the ones after it.
    busy_wait_until(from_us_since_boot(deadline));
    const uint64_t start = time_us_64();
    control_fn_(control_arg_, kDt);
    const uint64_t end = time_us_64();

    increment(ticks_);
    storeMax(max_late_us_, start - deadline);
    storeMax(max_us_, end - start);
    if (end - start > kControlPeriodUs) {
      increment(overruns_);
    }

    deadline += kControlPeriodUs;
    if (end > deadline + kMaxCatchUp * kControlPeriodUs) {
      deadline = end + kControlPeriodUs;  // too far behind: restart the grid
    }
  }
}

}  // namespace rp2040
}  // namespace robosim

#endif  // ARDUINO_ARCH_RP2040
