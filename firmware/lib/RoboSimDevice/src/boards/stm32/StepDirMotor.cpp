// The other builds compile every library source: this file is empty there.
#if defined(ARDUINO_ARCH_STM32)

#include "StepDirMotor.h"

#include "../../channel/Types.h"
#include "../../compat.h"

namespace robosim {
namespace stm32 {

namespace {
/// "Never": the counter parks here while a last pulse finishes.
constexpr uint32_t kParkedArr = 0xFFFFFFFFu;

/// A pin as an output at `level`, the level set first so the pin never shows
/// the other one.
PinName configureOutput(int pin, bool level) {
  const uint32_t p = static_cast<uint32_t>(pin);
  digitalWrite(p, level ? HIGH : LOW);
  pinMode(p, OUTPUT);
  digitalWrite(p, level ? HIGH : LOW);
  return digitalPinToPinName(p);
}

uint32_t llChannel(uint32_t channel) {
  switch (channel) {
    case 1:
      return LL_TIM_CHANNEL_CH1;
    case 2:
      return LL_TIM_CHANNEL_CH2;
    case 3:
      return LL_TIM_CHANNEL_CH3;
    case 4:
      return LL_TIM_CHANNEL_CH4;
    default:
      return 0;
  }
}
}  // namespace

StepDirMotor::StepDirMotor(const StepDirConfig& config) : config_(config) { updateScale(); }

void StepDirMotor::updateScale() {
  steps_per_rad_ = static_cast<float>(config_.steps_per_rev) *
                   static_cast<float>(config_.microsteps) / kTwoPi;
  // The shortest half-period: the maximum step rate, and never less than the
  // DIR setup time (a reversal waits one of them after DIR changes).
  const uint32_t from_rate =
      config_.max_step_rate > 0 ? tick_hz_ / (2 * config_.max_step_rate) : tick_hz_;
  const uint32_t from_dir =
      static_cast<uint32_t>((static_cast<uint64_t>(config_.dir_setup_us) * tick_hz_ + 999999u) /
                            1000000u);
  min_half_ticks_ = from_rate > from_dir ? from_rate : from_dir;
  if (min_half_ticks_ < 1) {
    min_half_ticks_ = 1;
  }
}

bool StepDirMotor::begin() {
  if (ready_) {
    return true;
  }
  enabled_ = false;
  running_ = false;
  if (config_.step_pin < 0 || config_.dir_pin < 0 || config_.max_step_rate == 0 ||
      config_.steps_per_rev == 0 || config_.microsteps == 0) {
    return false;
  }
  // EN first: the driver stays unpowered (SAFETY.md rule 1).
  if (config_.en_pin >= 0) {
    en_pin_ = configureOutput(config_.en_pin, !config_.en_active_high);
  }
  forward_ = true;
  dir_pin_ = configureOutput(config_.dir_pin, forward_ != config_.dir_invert);

  // STEP: which timer and channel the pin is on (the core's pin map).
  const PinName step = digitalPinToPinName(static_cast<uint32_t>(config_.step_pin));
  tim_ = static_cast<TIM_TypeDef*>(pinmap_peripheral(step, PinMap_TIM));
  if (tim_ == nullptr || !IS_TIM_32B_COUNTER_INSTANCE(tim_)) {
    tim_ = nullptr;
    return false;  // not a timer pin, or a 16-bit timer: the period wouldn't fit
  }
  const uint32_t function = pinmap_function(step, PinMap_TIM);
  channel_ = STM_PIN_CHANNEL(function);
  ll_channel_ = llChannel(channel_);
  if (ll_channel_ == 0 || STM_PIN_INVERTED(function)) {
    return false;
  }

  // The timer: clock on, then every register by hand (LL).
  timer_.setup(tim_);
  const uint32_t clock = timer_.getTimerClkFreq();
  uint32_t prescaler = clock / kTimerHz;
  if (prescaler < 1) {
    prescaler = 1;
  }
  tick_hz_ = clock / prescaler;
  updateScale();

  LL_TIM_DisableCounter(tim_);
  LL_TIM_DisableIT_UPDATE(tim_);
  LL_TIM_SetPrescaler(tim_, prescaler - 1);
  LL_TIM_DisableARRPreload(tim_);  // a new period applies at once (see the header)
  LL_TIM_SetAutoReload(tim_, kParkedArr);
  LL_TIM_OC_SetMode(tim_, ll_channel_, LL_TIM_OCMODE_FORCED_INACTIVE);  // STEP low
  LL_TIM_OC_SetPolarity(tim_, ll_channel_, LL_TIM_OCPOLARITY_HIGH);
  LL_TIM_OC_DisablePreload(tim_, ll_channel_);
  setCompare(min_half_ticks_);   // the pulse width
  LL_TIM_GenerateEvent_UPDATE(tim_);  // load the prescaler (always preloaded)
  LL_TIM_ClearFlag_UPDATE(tim_);
  LL_TIM_SetCounter(tim_, min_half_ticks_);  // past the pulse: low in PWM mode too
  LL_TIM_CC_EnableChannel(tim_, ll_channel_);
  pinmap_pinout(step, PinMap_TIM);  // now the pin follows the timer: low

  ready_ = true;
  return true;
}

void StepDirMotor::setCompare(uint32_t value) {
  switch (channel_) {
    case 1:
      LL_TIM_OC_SetCompareCH1(tim_, value);
      break;
    case 2:
      LL_TIM_OC_SetCompareCH2(tim_, value);
      break;
    case 3:
      LL_TIM_OC_SetCompareCH3(tim_, value);
      break;
    default:
      LL_TIM_OC_SetCompareCH4(tim_, value);
      break;
  }
}

bool StepDirMotor::setResolution(uint32_t steps_per_rev, uint32_t microsteps) {
  if (enabled() || steps_per_rev == 0 || microsteps == 0) {
    return false;
  }
  config_.steps_per_rev = steps_per_rev;
  config_.microsteps = microsteps;
  updateScale();
  return true;
}

void StepDirMotor::writeEnable(bool on) {
  if (en_pin_ != NC) {
    digitalWriteFast(en_pin_, on == config_.en_active_high ? HIGH : LOW);
  }
}

void StepDirMotor::writeDir(bool forward) {
  digitalWriteFast(dir_pin_, forward != config_.dir_invert ? HIGH : LOW);
  forward_ = forward;
}

void StepDirMotor::enable() {
  if (!ready_) {
    return;  // begin() failed: never power a driver we can't step or stop
  }
  // Stopped, past the pulse, then PWM mode: STEP stays low.
  LL_TIM_DisableCounter(tim_);
  LL_TIM_SetAutoReload(tim_, kParkedArr);
  LL_TIM_SetCounter(tim_, min_half_ticks_);
  LL_TIM_OC_SetMode(tim_, ll_channel_, LL_TIM_OCMODE_PWM1);
  running_ = false;
  writeEnable(true);
  enabled_ = true;
}

void StepDirMotor::disable() {
  // Order matters: no new edges, then the driver off, then STEP low.
  enabled_ = false;
  running_ = false;
  if (ready_) {
    LL_TIM_DisableCounter(tim_);
  }
  writeEnable(false);
  if (ready_) {
    LL_TIM_OC_SetMode(tim_, ll_channel_, LL_TIM_OCMODE_FORCED_INACTIVE);
  }
}

void StepDirMotor::standStill() {
  running_ = false;
  if (!LL_TIM_IsEnabledCounter(tim_)) {
    return;  // already stopped, STEP low
  }
  LL_TIM_DisableCounter(tim_);
  if (LL_TIM_GetCounter(tim_) < min_half_ticks_) {
    // A pulse is running: let it end, with no rising edge after it. The next
    // tick finds STEP low and stops the counter.
    LL_TIM_SetAutoReload(tim_, kParkedArr);
    LL_TIM_EnableCounter(tim_);
  }
}

void StepDirMotor::setOutput(float u) {
  if (!enabled()) {
    return;
  }
  const float max = capabilities().max_output;
  if (!isfinite(u)) {
    u = 0.0f;
  }
  u = u > max ? max : (u < -max ? -max : u);
  const float rate = fabs(u) * steps_per_rad_;  // steps/s
  if (!(rate >= kMinStepRate)) {
    standStill();
    return;
  }
  // The period in ticks: never faster than two shortest half-periods. At
  // kMinStepRate it is 2 s = 2e7 ticks, well inside 32 bits.
  uint32_t period = static_cast<uint32_t>(lround(static_cast<float>(tick_hz_) / rate));
  if (period < 2 * min_half_ticks_) {
    period = 2 * min_half_ticks_;
  }
  const bool forward = u > 0.0f;

  if (running_ && forward == forward_) {
    // The same direction: the step being timed now gets the new period.
    LL_TIM_SetAutoReload(tim_, period - 1);
    if (LL_TIM_GetCounter(tim_) > period - 1) {
      // Already late for the new period (it missed the reload value): step
      // now. STEP is low here (counter > ARR > pulse width).
      LL_TIM_GenerateEvent_UPDATE(tim_);
    }
    return;
  }

  // A start, or a reversal: needs STEP low with the counter stopped.
  LL_TIM_DisableCounter(tim_);
  if (LL_TIM_GetCounter(tim_) < min_half_ticks_) {
    // In a pulse: let it finish, try again next tick (1 ms).
    LL_TIM_SetAutoReload(tim_, kParkedArr);
    LL_TIM_EnableCounter(tim_);
    running_ = false;
    return;
  }
  if (forward != forward_) {
    writeDir(forward);
  }
  // The first rising edge one shortest half-period from now: the DIR setup
  // time, and at least a minimum period after the last edge.
  LL_TIM_SetAutoReload(tim_, period - 1);
  LL_TIM_SetCounter(tim_, period - min_half_ticks_);
  LL_TIM_EnableCounter(tim_);
  running_ = true;
}

MotorCapabilities StepDirMotor::capabilities() const {
  MotorCapabilities caps;
  caps.max_output =
      steps_per_rad_ > 0.0f ? static_cast<float>(config_.max_step_rate) / steps_per_rad_ : 0.0f;
  caps.velocity_output = true;
  caps.current_sense = false;
  return caps;
}

}  // namespace stm32
}  // namespace robosim

#endif  // ARDUINO_ARCH_STM32
