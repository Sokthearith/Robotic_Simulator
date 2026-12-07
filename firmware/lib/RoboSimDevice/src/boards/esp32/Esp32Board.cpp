// The native builds compile every library source: this file is empty there.
#if defined(ESP_PLATFORM)

#include "Esp32Board.h"

#include <Arduino.h>
#include <esp_mac.h>
#include <esp_timer.h>
#include <stdio.h>

// The control period is counted in FreeRTOS ticks.
#if configTICK_RATE_HZ != 1000
#error "Esp32Board's 1 kHz control task needs CONFIG_FREERTOS_HZ=1000"
#endif

namespace robosim {
namespace esp32 {

bool Esp32Board::begin() {
  if (mutex_ == nullptr) {
    mutex_ = xSemaphoreCreateMutexStatic(&mutex_storage_);
  }

  if (config_.estop_pin >= 0) {
    pinMode(config_.estop_pin, config_.estop_pullup ? INPUT_PULLUP : INPUT);
    estop_ = estopRaw();  // an E-stop pressed at power-up counts at once
    estop_clear_since_us_ = micros();
  }
  uint8_t mac[6] = {};
  if (esp_efuse_mac_get_default(mac) == ESP_OK) {
    snprintf(uid_, sizeof(uid_), "%02X%02X%02X%02X%02X%02X", mac[0], mac[1], mac[2], mac[3],
             mac[4], mac[5]);
  }
  return mutex_ != nullptr;
}

uint64_t Esp32Board::micros() { return static_cast<uint64_t>(esp_timer_get_time()); }

bool Esp32Board::estopRaw() const {
  const bool high = digitalRead(config_.estop_pin) == HIGH;
  return high == config_.estop_active_high;
}

bool Esp32Board::estopActive() {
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

bool Esp32Board::vbus(double* volts) {
  if (config_.vbus_pin < 0 || volts == nullptr) {
    return false;
  }
  const uint32_t mv = analogReadMilliVolts(static_cast<uint8_t>(config_.vbus_pin));
  *volts = static_cast<double>(mv) * 0.001 * static_cast<double>(config_.vbus_scale);
  return true;
}

void Esp32Board::lock() {
  if (mutex_ != nullptr) {
    xSemaphoreTake(mutex_, portMAX_DELAY);
  }
}

void Esp32Board::unlock() {
  if (mutex_ != nullptr) {
    xSemaphoreGive(mutex_);
  }
}

bool Esp32Board::startControlTask(ControlFn fn, void* arg) {
  if (control_task_ != nullptr || fn == nullptr || mutex_ == nullptr) {
    return false;
  }
  control_fn_ = fn;
  control_arg_ = arg;
  control_task_ = xTaskCreateStaticPinnedToCore(
      &Esp32Board::controlTaskMain, "robosim_ctrl", kControlStackBytes, this, kControlPriority,
      control_stack_, &control_tcb_, kControlCore);
  return control_task_ != nullptr;
}

ControlStats Esp32Board::controlStats() const {
  return ControlStats{ticks_.load(), overruns_.load(), max_us_.load()};
}

void Esp32Board::controlTaskMain(void* self) { static_cast<Esp32Board*>(self)->runControl(); }

void Esp32Board::runControl() {
  constexpr float kDt = static_cast<float>(kControlPeriodMs) * 0.001f;
  constexpr uint64_t kPeriodUs = kControlPeriodMs * 1000ULL;
  const TickType_t period = pdMS_TO_TICKS(kControlPeriodMs);
  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    // A fixed rate: the next wake-up is one period after the last one, so a
    // late tick doesn't shift the ones after it.
    vTaskDelayUntil(&wake, period);
    const uint64_t start = micros();
    control_fn_(control_arg_, kDt);
    const uint64_t took = micros() - start;

    ticks_.fetch_add(1, std::memory_order_relaxed);
    if (took > kPeriodUs) {
      overruns_.fetch_add(1, std::memory_order_relaxed);
    }
    const uint32_t took32 = took > UINT32_MAX ? UINT32_MAX : static_cast<uint32_t>(took);
    if (took32 > max_us_.load(std::memory_order_relaxed)) {
      max_us_.store(took32, std::memory_order_relaxed);
    }
  }
}

}  // namespace esp32
}  // namespace robosim

#endif  // ESP_PLATFORM
