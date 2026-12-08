// The other builds compile every library source: this file is empty there.
#if defined(ARDUINO_ARCH_STM32)

#include "Stm32Board.h"

#include <stdio.h>

namespace robosim {
namespace stm32 {

namespace {
constexpr float kDt = 1.0f / static_cast<float>(Stm32Board::kControlHz);

/// One 32-bit word of the 96-bit unique id (RM0390 §34.1).
uint32_t uidWord(uint32_t offset) {
  return *reinterpret_cast<const volatile uint32_t*>(UID_BASE + offset);
}
}  // namespace

bool Stm32Board::begin() {
  // The CPU cycle counter (DWT), to time the control tick.
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  cycles_per_us_ = SystemCoreClock / 1000000u;
  if (cycles_per_us_ == 0) {
    cycles_per_us_ = 1;
  }

  if (config_.estop_pin >= 0) {
    pinMode(static_cast<uint32_t>(config_.estop_pin), config_.estop_pullup ? INPUT_PULLUP : INPUT);
    estop_ = estopRaw();  // an E-stop pressed at power-up counts at once
    estop_clear_since_us_ = micros();
  }
  if (config_.vbus_pin >= 0) {
    analogReadResolution(12);
  }
  // Most significant word first, like a number: 24 hex digits.
  snprintf(uid_, sizeof(uid_), "%08lX%08lX%08lX", static_cast<unsigned long>(uidWord(8)),
           static_cast<unsigned long>(uidWord(4)), static_cast<unsigned long>(uidWord(0)));
  return true;
}

uint64_t Stm32Board::micros() {
  // Read the clock with interrupts on (the core's micros() needs the SysTick
  // interrupt), then extend it with them off: a caller that preempted this
  // one may have moved micros_last_ on since the reading.
  const uint32_t now = ::micros();
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  uint64_t result;
  if (static_cast<int32_t>(now - micros_last_) >= 0) {
    if (now < micros_last_) {
      ++micros_high_;  // the 32-bit clock wrapped
    }
    micros_last_ = now;
    result = (static_cast<uint64_t>(micros_high_) << 32) | now;
  } else {
    // Older than the last reading (a preempting caller read later): never go back.
    result = (static_cast<uint64_t>(micros_high_) << 32) | micros_last_;
  }
  __set_PRIMASK(primask);
  return result;
}

bool Stm32Board::estopRaw() const {
  const bool high = digitalRead(static_cast<uint32_t>(config_.estop_pin)) == HIGH;
  return high == config_.estop_active_high;
}

bool Stm32Board::estopActive() {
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

bool Stm32Board::vbus(double* volts) {
  if (config_.vbus_pin < 0 || volts == nullptr) {
    return false;
  }
  const int raw = analogRead(static_cast<uint32_t>(config_.vbus_pin));
  *volts = static_cast<double>(raw) / 4095.0 * static_cast<double>(config_.vbus_vref) *
           static_cast<double>(config_.vbus_scale);
  return true;
}

void Stm32Board::lock() {
  // Inside an interrupt (the control tick itself): already exclusive.
  if (!started_ || __get_IPSR() != 0) {
    return;
  }
  NVIC_DisableIRQ(irq_);
  __DSB();  // the mask is in effect before the caller touches a channel
  __ISB();
}

void Stm32Board::unlock() {
  if (!started_ || __get_IPSR() != 0) {
    return;
  }
  NVIC_EnableIRQ(irq_);  // a tick that fell due meanwhile runs now
}

bool Stm32Board::startControlTask(ControlFn fn, void* arg) {
  if (started_ || fn == nullptr || config_.control_timer == nullptr) {
    return false;
  }
  control_fn_ = fn;
  control_arg_ = arg;
  timer_.setup(config_.control_timer);
  irq_ = getTimerUpIrq(config_.control_timer);
  timer_.setOverflow(kControlHz, HERTZ_FORMAT);
  timer_.setInterruptPriority(config_.control_priority, 0);
  timer_.attachInterrupt([this]() { onTick(); });  // one pointer: no heap
  started_ = true;  // from here on lock() masks the interrupt
  timer_.resume();
  return true;
}

ControlStats Stm32Board::controlStats() const {
  return ControlStats{ticks_, overruns_, max_cycles_ / cycles_per_us_};
}

// In the control timer's interrupt, after HAL_TIM_IRQHandler cleared the
// update flag.
void Stm32Board::onTick() {
  const uint32_t start = DWT->CYCCNT;
  control_fn_(control_arg_, kDt);
  const uint32_t took = DWT->CYCCNT - start;

  ticks_ = ticks_ + 1;
  if (LL_TIM_IsActiveFlag_UPDATE(config_.control_timer)) {
    overruns_ = overruns_ + 1;  // the next period ended while this tick ran
  }
  if (took > max_cycles_) {
    max_cycles_ = took;
  }
}

}  // namespace stm32
}  // namespace robosim

#endif  // ARDUINO_ARCH_STM32
