// The native builds compile every library source: this file is empty there.
#if defined(ESP_PLATFORM)

#include "StepDirMotor.h"

#include <driver/gpio.h>
#include <esp_attr.h>

#include <cmath>

#include "../../channel/Types.h"

namespace robosim {
namespace esp32 {

namespace {
/// With no step due, the interrupt still looks at the command every 1 ms, so
/// a new speed starts within 1 ms (and very slow rates react as fast).
constexpr uint64_t kIdleTicks = StepDirMotor::kTimerHz / 1000;
/// The soonest the next alarm is set after the current count (5 µs).
constexpr uint64_t kMinTicks = StepDirMotor::kTimerHz / 200000;
/// The longest half-period: 1 s (a 0.5 steps/s rate, kMinStepRate).
constexpr uint32_t kMaxHalfTicks = StepDirMotor::kTimerHz;

inline void IRAM_ATTR writePin(int pin, bool high) {
  gpio_set_level(static_cast<gpio_num_t>(pin), high ? 1 : 0);
}

bool configureOutput(int pin, bool level) {
  // Set the output latch first, so the pin never shows the other level.
  writePin(pin, level);
  gpio_config_t io = {};
  io.pin_bit_mask = 1ULL << static_cast<unsigned>(pin);
  io.mode = GPIO_MODE_OUTPUT;
  io.pull_up_en = GPIO_PULLUP_DISABLE;
  io.pull_down_en = GPIO_PULLDOWN_DISABLE;
  io.intr_type = GPIO_INTR_DISABLE;
  if (gpio_config(&io) != ESP_OK) {
    return false;
  }
  writePin(pin, level);
  return true;
}
}  // namespace

StepDirMotor::StepDirMotor(const StepDirConfig& config) : config_(config) { updateScale(); }

void StepDirMotor::updateScale() {
  steps_per_rad_ = static_cast<float>(config_.steps_per_rev) *
                   static_cast<float>(config_.microsteps) / kTwoPi;
  // The shortest half-period: the maximum step rate, and never less than the
  // DIR setup time (a reversal waits one half-period after DIR changes).
  const uint32_t from_rate =
      config_.max_step_rate > 0 ? kTimerHz / (2 * config_.max_step_rate) : kMaxHalfTicks;
  const uint32_t from_dir = config_.dir_setup_us * (kTimerHz / 1000000);
  min_half_ticks_ = from_rate > from_dir ? from_rate : from_dir;
  if (min_half_ticks_ < 1) {
    min_half_ticks_ = 1;
  }
}

bool StepDirMotor::begin() {
  if (ready_) {
    return true;
  }
  enabled_.store(false);
  half_ticks_.store(0);
  if (config_.step_pin < 0 || config_.dir_pin < 0 || config_.max_step_rate == 0 ||
      config_.steps_per_rev == 0 || config_.microsteps == 0) {
    return false;
  }
  // EN first: the driver stays unpowered (SAFETY.md rule 1).
  if (config_.en_pin >= 0 && !configureOutput(config_.en_pin, !config_.en_active_high)) {
    return false;
  }
  if (!configureOutput(config_.step_pin, false) ||
      !configureOutput(config_.dir_pin, config_.dir_invert)) {
    return false;
  }
  step_high_ = false;
  forward_ = true;

  gptimer_config_t timer_config = {};
  timer_config.clk_src = GPTIMER_CLK_SRC_DEFAULT;
  timer_config.direction = GPTIMER_COUNT_UP;
  timer_config.resolution_hz = kTimerHz;
  if (gptimer_new_timer(&timer_config, &timer_) != ESP_OK) {
    timer_ = nullptr;
    return false;
  }
  gptimer_event_callbacks_t callbacks = {};
  callbacks.on_alarm = &StepDirMotor::onAlarm;
  gptimer_alarm_config_t first = {};
  first.alarm_count = kIdleTicks;
  if (gptimer_register_event_callbacks(timer_, &callbacks, this) != ESP_OK ||
      gptimer_enable(timer_) != ESP_OK || gptimer_set_alarm_action(timer_, &first) != ESP_OK ||
      gptimer_start(timer_) != ESP_OK) {
    return false;
  }
  ready_ = true;
  return true;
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
  if (config_.en_pin >= 0) {
    writePin(config_.en_pin, on == config_.en_active_high);
  }
}

void StepDirMotor::enable() {
  if (!ready_) {
    return;  // begin() failed: never power a driver we can't step or stop
  }
  half_ticks_.store(0);
  writeEnable(true);
  enabled_.store(true);
}

void StepDirMotor::disable() {
  // Order matters: no new edges, then the driver off, then STEP low.
  enabled_.store(false);
  half_ticks_.store(0);
  writeEnable(false);
  if (config_.step_pin >= 0) {
    writePin(config_.step_pin, false);
  }
}

void StepDirMotor::setOutput(float u) {
  if (!enabled()) {
    return;
  }
  const float max = capabilities().max_output;
  if (!std::isfinite(u)) {
    u = 0.0f;
  }
  u = u > max ? max : (u < -max ? -max : u);
  const float rate = std::fabs(u) * steps_per_rad_;  // steps/s
  int32_t half = 0;
  if (rate >= kMinStepRate) {
    float ticks = static_cast<float>(kTimerHz) / (2.0f * rate);
    if (ticks > static_cast<float>(kMaxHalfTicks)) {
      ticks = static_cast<float>(kMaxHalfTicks);
    }
    half = static_cast<int32_t>(std::lround(ticks));
    if (half < static_cast<int32_t>(min_half_ticks_)) {
      half = static_cast<int32_t>(min_half_ticks_);
    }
    if (u < 0.0f) {
      half = -half;
    }
  }
  half_ticks_.store(half, std::memory_order_relaxed);
}

MotorCapabilities StepDirMotor::capabilities() const {
  MotorCapabilities caps;
  caps.max_output =
      steps_per_rad_ > 0.0f ? static_cast<float>(config_.max_step_rate) / steps_per_rad_ : 0.0f;
  caps.velocity_output = true;
  caps.current_sense = false;
  return caps;
}

bool IRAM_ATTR StepDirMotor::onAlarm(gptimer_handle_t timer,
                                     const gptimer_alarm_event_data_t* event, void* self) {
  StepDirMotor* motor = static_cast<StepDirMotor*>(self);
  return motor->alarm(timer, event->alarm_value, event->count_value);
}

// The step generator. `now` is the time this alarm was set for, so edges stay
// on schedule whatever the interrupt latency; `count` is the timer's count
// when the interrupt started.
bool IRAM_ATTR StepDirMotor::alarm(gptimer_handle_t timer, uint64_t now, uint64_t count) {
  const int32_t cmd =
      enabled_.load(std::memory_order_relaxed) ? half_ticks_.load(std::memory_order_relaxed) : 0;
  uint64_t next = now + kIdleTicks;
  if (cmd == 0) {
    if (step_high_) {  // finish the pulse that was running
      writePin(config_.step_pin, false);
      step_high_ = false;
      last_edge_ = now;
    }
  } else {
    const bool forward = cmd > 0;
    const uint64_t half = static_cast<uint64_t>(forward ? cmd : -static_cast<int64_t>(cmd));
    if (step_high_) {
      if (now - last_edge_ >= half) {
        writePin(config_.step_pin, false);
        step_high_ = false;
        last_edge_ = now;
      }
    } else if (forward != forward_) {
      // STEP is low: change DIR, and the next rising edge waits a whole
      // half-period (>= dir_setup_us) from now.
      writePin(config_.dir_pin, forward != config_.dir_invert);
      forward_ = forward;
      last_edge_ = now;
    } else if (now - last_edge_ >= half) {
      writePin(config_.step_pin, true);
      step_high_ = true;
      last_edge_ = now;
      steps_.store(steps_.load(std::memory_order_relaxed) + (forward ? 1 : -1),
                   std::memory_order_relaxed);
    }
    const uint64_t due = last_edge_ + half;
    if (due < next) {
      next = due;
    }
  }
  if (next < count + kMinTicks) {
    next = count + kMinTicks;  // late: never set an alarm in the past
  }
  gptimer_alarm_config_t alarm = {};
  alarm.alarm_count = next;
  gptimer_set_alarm_action(timer, &alarm);
  return false;  // no task woken
}

}  // namespace esp32
}  // namespace robosim

#endif  // ESP_PLATFORM
