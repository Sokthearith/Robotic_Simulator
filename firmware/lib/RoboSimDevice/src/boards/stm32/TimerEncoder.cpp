// The other builds compile every library source: this file is empty there.
#if defined(ARDUINO_ARCH_STM32)

#include "TimerEncoder.h"

#include "../../channel/Types.h"
#include "../../compat.h"

namespace robosim {
namespace stm32 {

namespace {
/// The timer and channel (1..4) a pin is on, from the core's pin map.
TIM_TypeDef* timerOf(PinName pin, uint32_t* channel) {
  TIM_TypeDef* tim = static_cast<TIM_TypeDef*>(pinmap_peripheral(pin, PinMap_TIM));
  const uint32_t function = pinmap_function(pin, PinMap_TIM);
  *channel = STM_PIN_INVERTED(function) ? 0 : STM_PIN_CHANNEL(function);
  return tim;
}

void inputPin(PinName pin, bool pullup) {
  pinmap_pinout(pin, PinMap_TIM);  // alternate function: the timer's input
  LL_GPIO_SetPinPull(get_GPIO_Port(STM_PORT(pin)), STM_LL_GPIO_PIN(pin),
                     pullup ? LL_GPIO_PULL_UP : LL_GPIO_PULL_NO);
}
}  // namespace

bool TimerEncoder::begin() {
  if (ready_) {
    return true;
  }
  if (config_.pin_a < 0 || config_.pin_b < 0 || config_.cpr == 0 ||
      !(config_.max_rev_per_s > 0.0f)) {
    return false;
  }
  const PinName a = digitalPinToPinName(static_cast<uint32_t>(config_.pin_a));
  const PinName b = digitalPinToPinName(static_cast<uint32_t>(config_.pin_b));
  uint32_t channel_a = 0;
  uint32_t channel_b = 0;
  TIM_TypeDef* tim = timerOf(a, &channel_a);
  if (tim == nullptr || tim != timerOf(b, &channel_b) || channel_a != 1 || channel_b != 2 ||
      !IS_TIM_ENCODER_INTERFACE_INSTANCE(tim)) {
    return false;  // encoder mode reads TI1 and TI2 of one timer
  }
  tim_ = tim;

  timer_.setup(tim_);  // the clock on; the rest by hand (LL)
  LL_TIM_DisableCounter(tim_);
  LL_TIM_DisableIT_UPDATE(tim_);
  LL_TIM_SetPrescaler(tim_, 0);
  LL_TIM_SetAutoReload(tim_, 0xFFFF);  // 16 bits on every timer (see the header)
  LL_TIM_SetEncoderMode(tim_, LL_TIM_ENCODERMODE_X4_TI12);
  const uint32_t channels[] = {LL_TIM_CHANNEL_CH1, LL_TIM_CHANNEL_CH2};
  for (const uint32_t ch : channels) {
    LL_TIM_IC_SetActiveInput(tim_, ch, LL_TIM_ACTIVEINPUT_DIRECTTI);
    LL_TIM_IC_SetPrescaler(tim_, ch, LL_TIM_ICPSC_DIV1);
    LL_TIM_IC_SetFilter(tim_, ch, config_.filter);
    LL_TIM_IC_SetPolarity(tim_, ch, LL_TIM_IC_POLARITY_RISING);
  }
  LL_TIM_CC_EnableChannel(tim_, LL_TIM_CHANNEL_CH1 | LL_TIM_CHANNEL_CH2);
  LL_TIM_GenerateEvent_UPDATE(tim_);  // load the prescaler and ARR
  LL_TIM_ClearFlag_UPDATE(tim_);
  LL_TIM_SetCounter(tim_, 0);
  inputPin(a, config_.pullups);
  inputPin(b, config_.pullups);
  LL_TIM_EnableCounter(tim_);

  last_raw_ = static_cast<uint16_t>(LL_TIM_GetCounter(tim_));
  counts_ = 0;
  velocity_ = 0.0f;
  jumped_ = false;
  ready_ = true;
  return true;
}

bool TimerEncoder::setCpr(uint32_t cpr) {
  if (cpr == 0) {
    return false;
  }
  config_.cpr = cpr;
  return true;
}

void TimerEncoder::update(float dt) {
  if (!ready_ || !(dt > 0.0f)) {
    return;
  }
  const uint16_t raw = static_cast<uint16_t>(LL_TIM_GetCounter(tim_));
  // The 16-bit two's-complement difference: right across the counter's wrap.
  const int16_t delta = static_cast<int16_t>(static_cast<uint16_t>(raw - last_raw_));
  last_raw_ = raw;

  const float max_counts = config_.max_rev_per_s * static_cast<float>(config_.cpr) * dt + 4.0f;
  if (fabs(static_cast<float>(delta)) > max_counts) {
    jumped_ = true;
  }

  const int32_t d = config_.invert ? -static_cast<int32_t>(delta) : static_cast<int32_t>(delta);
  counts_ += d;

  const float rad_per_count = kTwoPi / static_cast<float>(config_.cpr);
  const float raw_velocity = static_cast<float>(d) * rad_per_count / dt;
  const float alpha = dt / (config_.velocity_tau_s + dt);
  velocity_ += alpha * (raw_velocity - velocity_);
}

float TimerEncoder::position() const {
  return static_cast<float>(static_cast<double>(counts_) * (2.0 * M_PI) /
                            static_cast<double>(config_.cpr));
}

}  // namespace stm32
}  // namespace robosim

#endif  // ARDUINO_ARCH_STM32
