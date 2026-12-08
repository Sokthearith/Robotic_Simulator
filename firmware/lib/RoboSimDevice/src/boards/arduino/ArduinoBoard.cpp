// The native builds compile every library source: this file is empty there.
#if defined(ARDUINO)

#include "ArduinoBoard.h"

#if defined(__AVR__)
#include <avr/eeprom.h>
#include <avr/interrupt.h>
#endif

namespace robosim {
namespace arduino {

#if ROBOSIM_ARDUINO_TIMER1
namespace {
/// The board whose control tick Timer1 runs (one at most).
ArduinoBoard* volatile g_control_board = nullptr;
/// Timer1 runs at F_CPU / 8.
constexpr uint32_t kTimerPrescaler = 8;
}  // namespace
#endif

#if defined(__AVR__) && defined(E2END)
namespace {
/// A character allowed in an EEPROM uid (readUid()).
bool uidChar(uint8_t c) {
  return (c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
         c == '-' || c == '_';
}
}  // namespace
#endif

bool ArduinoBoard::begin() {
  if (config_.control_hz < kMinControlHz || config_.control_hz > kMaxControlHz) {
    return false;
  }
  if (config_.estop_pin >= 0) {
    pinMode(config_.estop_pin, config_.estop_pullup ? INPUT_PULLUP : INPUT);
    estop_ = estopRaw();  // an E-stop pressed at power-up counts at once
    estop_clear_since_ms_ = ::millis();
  }
  readUid();
  begun_ = true;
  return true;
}

void ArduinoBoard::readUid() {
  const char* fallback = config_.uid != nullptr ? config_.uid : "0";
  size_t n = 0;
  while (fallback[n] != '\0' && n < kMaxUidLength) {
    uid_[n] = fallback[n];
    ++n;
  }
  uid_[n] = '\0';
#if defined(__AVR__) && defined(E2END)
  const int addr = config_.uid_eeprom_addr;
  if (addr < 0 || static_cast<uint32_t>(addr) + kMaxUidLength > static_cast<uint32_t>(E2END)) {
    return;
  }
  // 1 to kMaxUidLength id characters, then a 0 byte. An erased EEPROM reads
  // 0xFF, which isn't an id character: the compile-time uid stays.
  char stored[kMaxUidLength + 1];
  for (uint8_t i = 0; i <= kMaxUidLength; ++i) {
    const uint8_t c =
        eeprom_read_byte(reinterpret_cast<const uint8_t*>(static_cast<uintptr_t>(addr + i)));
    if (c == 0) {
      if (i == 0) {
        return;
      }
      stored[i] = '\0';
      for (uint8_t k = 0; k <= i; ++k) {
        uid_[k] = stored[k];
      }
      return;
    }
    if (!uidChar(c) || i == kMaxUidLength) {
      return;
    }
    stored[i] = static_cast<char>(c);
  }
#endif
}

uint64_t ArduinoBoard::micros() {
  const uint32_t now = ::micros();
  if (now < last_micros_) {
    ++micros_high_;  // the 32-bit count wrapped (every ~71.6 min)
  }
  last_micros_ = now;
  return (static_cast<uint64_t>(micros_high_) << 32) | now;
}

bool ArduinoBoard::estopRaw() const {
  const bool high = digitalRead(config_.estop_pin) == HIGH;
  return high == config_.estop_active_high;
}

bool ArduinoBoard::estopActive() {
  if (config_.estop_pin < 0) {
    return false;
  }
  const uint32_t now = ::millis();
  if (estopRaw()) {
    // Active: report it at once, and restart the release timer.
    estop_ = true;
    estop_clear_since_ms_ = now;
  } else if (estop_ && now - estop_clear_since_ms_ >= config_.estop_release_ms) {
    // Released, and it stayed released long enough (switch bounce, noise).
    estop_ = false;
  }
  return estop_;
}

bool ArduinoBoard::vbus(double* volts) {
  if (config_.vbus_pin < 0 || volts == nullptr || config_.adc_max == 0) {
    return false;
  }
  const int raw = analogRead(config_.vbus_pin);
  *volts = static_cast<double>(raw) * static_cast<double>(config_.adc_ref_volts) /
           static_cast<double>(config_.adc_max) * static_cast<double>(config_.vbus_scale);
  return true;
}

bool ArduinoBoard::startControl(ControlFn fn, void* arg) {
  if (!begun_ || fn == nullptr || control_fn_ != nullptr) {
    return false;
  }
  const uint16_t hz = config_.control_hz;
  period_us_ = 1000000UL / hz;
  control_dt_ = 1.0f / static_cast<float>(hz);
#if ROBOSIM_ARDUINO_TIMER1
  if (g_control_board != nullptr) {
    return false;
  }
  const uint8_t sreg = SREG;
  cli();
  control_fn_ = fn;
  control_arg_ = arg;
  g_control_board = this;
  // Timer1: CTC mode (TOP = OCR1A), F_CPU / 8, a compare-match interrupt
  // every period. This replaces the core's PWM set-up of Timer1.
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1 = 0;
  OCR1A = static_cast<uint16_t>(F_CPU / kTimerPrescaler / hz - 1);
  TIFR1 = _BV(OCF1A);   // nothing pending
  TIMSK1 = _BV(OCIE1A);  // the compare-match interrupt only
  TCCR1B = _BV(WGM12) | _BV(CS11);
  SREG = sreg;
#else
  control_fn_ = fn;
  control_arg_ = arg;
  next_due_us_ = ::micros() + period_us_;
#endif
  return true;
}

void ArduinoBoard::pollControl() {
#if !ROBOSIM_ARDUINO_TIMER1
  if (control_fn_ == nullptr) {
    return;
  }
  const uint32_t now = ::micros();
  if (static_cast<int32_t>(now - next_due_us_) < 0) {
    return;  // not due yet
  }
  const uint32_t due = next_due_us_;
  const uint32_t late = now - due;
  if (late >= period_us_) {
    // A whole period late (poll() ran long): skip the missed ticks, don't
    // run them back to back.
    overruns_ = overruns_ + late / period_us_;
    next_due_us_ = now + period_us_;
  } else {
    next_due_us_ = due + period_us_;
  }
  control_fn_(control_arg_, control_dt_);
  const uint32_t took = ::micros() - (late >= period_us_ ? now : due);
  ticks_ = ticks_ + 1;
  if (took > max_us_) {
    max_us_ = took;
  }
#endif
}

void ArduinoBoard::onControlInterrupt() {
#if ROBOSIM_ARDUINO_TIMER1
  // Interrupts are off here (an AVR ISR starts with them off).
  TIMSK1 &= static_cast<uint8_t>(~_BV(OCIE1A));  // no re-entry
  in_control_ = true;
  sei();  // encoders and the UART keep running during the tick
  control_fn_(control_arg_, control_dt_);
  cli();
  in_control_ = false;

  // TCNT1 counts from the compare match that started this tick.
  uint32_t took = TCNT1;
  if (TIFR1 & _BV(OCF1A)) {
    // The next period started during the tick: skip it, so loop() runs.
    TIFR1 = _BV(OCF1A);
    overruns_ = overruns_ + 1;
    took += static_cast<uint32_t>(OCR1A) + 1;
  }
  took = took * kTimerPrescaler / (F_CPU / 1000000UL);
  ticks_ = ticks_ + 1;
  if (took > max_us_) {
    max_us_ = took;
  }
  TIMSK1 |= _BV(OCIE1A);
#endif
}

ControlStats ArduinoBoard::controlStats() const {
#if ROBOSIM_ARDUINO_TIMER1
  const uint8_t sreg = SREG;
  cli();
  const ControlStats stats{ticks_, overruns_, max_us_};
  SREG = sreg;
  return stats;
#else
  return ControlStats{ticks_, overruns_, max_us_};
#endif
}

void ArduinoBoard::lock() {
#if ROBOSIM_ARDUINO_TIMER1
  // Inside the tick: nothing to exclude (one core). Before startControl():
  // no tick to exclude yet.
  if (in_control_ || control_fn_ == nullptr) {
    return;
  }
  const uint8_t sreg = SREG;
  cli();
  TIMSK1 &= static_cast<uint8_t>(~_BV(OCIE1A));
  SREG = sreg;
#endif
}

void ArduinoBoard::unlock() {
#if ROBOSIM_ARDUINO_TIMER1
  if (in_control_ || control_fn_ == nullptr) {
    return;
  }
  const uint8_t sreg = SREG;
  cli();
  TIMSK1 |= _BV(OCIE1A);  // a tick that fell due meanwhile runs now
  SREG = sreg;
#endif
}

}  // namespace arduino
}  // namespace robosim

#if ROBOSIM_ARDUINO_TIMER1
ISR(TIMER1_COMPA_vect) {
  robosim::arduino::ArduinoBoard* board = robosim::arduino::g_control_board;
  if (board != nullptr) {
    board->onControlInterrupt();
  }
}
#endif

#endif  // ARDUINO
