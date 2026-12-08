// The native builds compile every library source: this file is empty there.
#if defined(ARDUINO)

#include "InterruptQuadratureEncoder.h"

#include <Arduino.h>

#include "../../channel/Types.h"
#include "../../compat.h"

#if defined(ESP_PLATFORM)
#define ROBOSIM_EDGE_ISR IRAM_ATTR  // an ESP32 interrupt must live in RAM
#else
#define ROBOSIM_EDGE_ISR
#endif

#if defined(__AVR__)
#include <avr/pgmspace.h>
#define ROBOSIM_STEP_TABLE PROGMEM  // 16 bytes less RAM; one more cycle per edge
#define ROBOSIM_STEP(i) static_cast<int8_t>(pgm_read_byte(&kStep[i]))
#else
#define ROBOSIM_STEP_TABLE
#define ROBOSIM_STEP(i) kStep[i]
#endif

namespace robosim {
namespace arduino {

namespace {

/// x4 decoding: the step for (previous A/B << 2) | new A/B, Gray code order
/// 00 → 01 → 11 → 10 → 00 counting up. 0 for no change, and for a change of
/// both levels (an edge missed), which onEdge() counts separately.
const int8_t kStep[16] ROBOSIM_STEP_TABLE = {
    0,  +1, -1, 0,   // from 00
    -1, 0,  0,  +1,  // from 01
    +1, 0,  0,  -1,  // from 10
    0,  -1, +1, 0,   // from 11
};

InterruptQuadratureEncoder* volatile g_encoders[InterruptQuadratureEncoder::kMaxEncoders] = {};

/// attachInterrupt() takes a plain function: one trampoline per slot.
template <uint8_t kSlot>
void ROBOSIM_EDGE_ISR edge() {
  static_assert(kSlot < InterruptQuadratureEncoder::kMaxEncoders, "no such slot");
  InterruptQuadratureEncoder* encoder = g_encoders[kSlot];
  if (encoder != nullptr) {
    encoder->onEdge();
  }
}

using Trampoline = void (*)();
const Trampoline kTrampolines[InterruptQuadratureEncoder::kMaxEncoders] = {&edge<0>, &edge<1>,
                                                                           &edge<2>};

bool interruptPin(int pin) {
  return pin >= 0 && digitalPinToInterrupt(pin) != NOT_AN_INTERRUPT;
}

}  // namespace

bool InterruptQuadratureEncoder::begin() {
  if (ready_) {
    return true;
  }
  if (!interruptPin(config_.pin_a) || !interruptPin(config_.pin_b) ||
      config_.pin_a == config_.pin_b || config_.cpr == 0 || config_.cpr > kMaxCpr ||
      !(config_.max_rev_per_s > 0.0f) || !(config_.velocity_tau_s >= 0.0f)) {
    return false;
  }
  uint8_t slot = kMaxEncoders;
  for (uint8_t i = 0; i < kMaxEncoders; ++i) {
    if (g_encoders[i] == nullptr) {
      slot = i;
      break;
    }
  }
  if (slot == kMaxEncoders) {
    return false;  // more than kMaxEncoders
  }

  pinMode(config_.pin_a, config_.pullups ? INPUT_PULLUP : INPUT);
  pinMode(config_.pin_b, config_.pullups ? INPUT_PULLUP : INPUT);
#if defined(__AVR__)
  in_a_ = portInputRegister(digitalPinToPort(config_.pin_a));
  in_b_ = portInputRegister(digitalPinToPort(config_.pin_b));
  mask_a_ = digitalPinToBitMask(config_.pin_a);
  mask_b_ = digitalPinToBitMask(config_.pin_b);
#endif

  state_ = readAB();
  raw_ = 0;
  invalid_ = 0;
  g_encoders[slot] = this;
  attachInterrupt(digitalPinToInterrupt(config_.pin_a), kTrampolines[slot], CHANGE);
  attachInterrupt(digitalPinToInterrupt(config_.pin_b), kTrampolines[slot], CHANGE);

  last_raw_ = 0;
  counts_ = 0;
  velocity_ = 0.0f;
  rad_per_count_ = kTwoPi / static_cast<float>(config_.cpr);
  dt_ = 0.0f;
  jumped_ = false;
  ready_ = true;
  return true;
}

uint8_t InterruptQuadratureEncoder::readAB() const {
#if defined(__AVR__)
  return static_cast<uint8_t>(((*in_a_ & mask_a_) ? 2 : 0) | ((*in_b_ & mask_b_) ? 1 : 0));
#else
  return static_cast<uint8_t>((digitalRead(config_.pin_a) == HIGH ? 2 : 0) |
                              (digitalRead(config_.pin_b) == HIGH ? 1 : 0));
#endif
}

void ROBOSIM_EDGE_ISR InterruptQuadratureEncoder::onEdge() {
  const uint8_t now = readAB();
  const uint8_t index = static_cast<uint8_t>((state_ << 2) | now);
  state_ = now;
  const int8_t step = ROBOSIM_STEP(index);
  if (step != 0) {
    raw_ = raw_ + step;
  } else if (((index >> 2) ^ now) == 3) {
    invalid_ = static_cast<uint16_t>(invalid_ + 1);  // both levels changed: an edge missed
  }
}

// Interrupts off for the copy, then back as they were: update() runs in the
// control tick, which may itself be an interrupt (ArduinoBoard, Timer1).
#if defined(__AVR__)
#define ROBOSIM_ATOMIC_COPY(dst, src) \
  do {                                 \
    const uint8_t sreg = SREG;         \
    cli();                             \
    dst = src;                         \
    SREG = sreg;                       \
  } while (0)
#else
#define ROBOSIM_ATOMIC_COPY(dst, src) \
  do {                                 \
    noInterrupts();                    \
    dst = src;                         \
    interrupts();                      \
  } while (0)
#endif

int32_t InterruptQuadratureEncoder::rawCount() const {
  // Four bytes: an edge interrupt between them would tear the value on AVR.
  int32_t raw;
  ROBOSIM_ATOMIC_COPY(raw, raw_);
  return raw;
}

uint16_t InterruptQuadratureEncoder::invalidTransitions() const {
  uint16_t n;
  ROBOSIM_ATOMIC_COPY(n, invalid_);
  return n;
}

bool InterruptQuadratureEncoder::setCpr(uint32_t cpr) {
  if (cpr == 0 || cpr > kMaxCpr) {
    return false;
  }
  config_.cpr = cpr;
  rad_per_count_ = kTwoPi / static_cast<float>(cpr);
  dt_ = 0.0f;  // the per-tick factors depend on cpr: recompute them
  return true;
}

float InterruptQuadratureEncoder::position() const {
  return static_cast<float>(counts_) * rad_per_count_;
}

void InterruptQuadratureEncoder::update(float dt) {
  if (!ready_ || !(dt > 0.0f)) {
    return;
  }
  if (dt != dt_) {
    // Float division is slow on an 8-bit AVR (~30 µs): the factors that only
    // depend on dt and the settings are computed once, not every tick.
    dt_ = dt;
    max_counts_ = config_.max_rev_per_s * static_cast<float>(config_.cpr) * dt + 4.0f;
    count_to_velocity_ = rad_per_count_ / dt;
    alpha_ = dt / (config_.velocity_tau_s + dt);
  }
  const int32_t raw = rawCount();
  // Two's-complement difference: right across the int32_t wrap too.
  int32_t delta = static_cast<int32_t>(static_cast<uint32_t>(raw) - static_cast<uint32_t>(last_raw_));
  last_raw_ = raw;
  if (delta != 0) {
    if (fabs(static_cast<float>(delta)) > max_counts_) {
      jumped_ = true;
    }
    if (config_.invert) {
      delta = -delta;
    }
    counts_ += delta;
  }
  const float raw_velocity =
      delta != 0 ? static_cast<float>(delta) * count_to_velocity_ : 0.0f;
  velocity_ += alpha_ * (raw_velocity - velocity_);
}

}  // namespace arduino
}  // namespace robosim

#endif  // ARDUINO
