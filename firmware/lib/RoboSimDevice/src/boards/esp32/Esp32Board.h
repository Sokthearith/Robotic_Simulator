// Esp32Board: IBoard for an ESP32 (HARDWARE_ABSTRACTION.md §6), plus the
// 1 kHz control task.
//
// - micros(): esp_timer_get_time(), 64 bits, never wraps.
// - uid(): the factory MAC address from eFuse, as 12 hex digits.
// - estopActive(): a digital input, fail-safe (see Esp32BoardConfig::estop_*).
// - vbus(): an ADC pin through a divider, when one is configured.
// - lock()/unlock(): a FreeRTOS mutex (priority inheritance), so poll() on
//   the Arduino loop task and controlTick() on the control task share the
//   channels safely. Never from an ISR.
// - startControlTask(): a FreeRTOS task pinned to a core that calls a
//   function every period with vTaskDelayUntil (a fixed rate, no drift).
//
// Threading on the placeholder board (src/esp32_placeholder/main.cpp):
//   core 1, priority 1   Arduino loop task: RoboSimDevice::poll()
//   core 1, priority 10  control task: RoboSimDevice::controlTick(0.001f)
//   core 1, ISR          StepDirMotor's step timer
//   core 0               Wi-Fi/BT stack (unused), esp_timer task, IPC
// The control task preempts poll(); poll() holds the lock only around
// channel access, and the mutex's priority inheritance bounds the wait.
#pragma once

#if !defined(ESP_PLATFORM)
#error "boards/esp32 builds only for an ESP32 (PlatformIO env esp32_placeholder)"
#endif

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <stdint.h>

#include <atomic>

#include "../../device/IBoard.h"

namespace robosim {
namespace esp32 {

/// Pins and wiring of the board. A pin of -1 means "not fitted".
struct Esp32BoardConfig {
  /// The E-stop input pin, or -1 for none (estopActive() is then always false).
  int estop_pin = -1;
  /// The level that means "E-stop active". Fail-safe wiring is a normally
  /// closed contact to GND with a pull-up: running = LOW; pressed, or a wire
  /// broken or unplugged = HIGH. So the safe default is active HIGH.
  bool estop_active_high = true;
  /// Turn on the ESP32's internal pull-up (about 45 kΩ). GPIO 34-39 have none.
  bool estop_pullup = true;
  /// The input must read inactive for this long before the E-stop counts as
  /// released. Becoming active is never delayed.
  uint32_t estop_release_ms = 50;
  /// The bus-voltage ADC pin (ADC1: GPIO 32-39), or -1 when not measured.
  int vbus_pin = -1;
  /// Bus volts per volt at the pin (the divider ratio, e.g. (100k + 10k) / 10k = 11).
  float vbus_scale = 1.0f;
};

/// The control task's timing, for diagnostics.
struct ControlStats {
  uint32_t ticks;     ///< calls so far
  uint32_t overruns;  ///< ticks that took longer than the period
  uint32_t max_us;    ///< the longest tick (µs)
};

class Esp32Board : public IBoard {
 public:
  /// The control function: `arg` as given, `dt` the period in seconds.
  using ControlFn = void (*)(void* arg, float dt);

  static constexpr uint32_t kControlPeriodMs = 1;  // 1 kHz
  static constexpr int kControlCore = 1;
  static constexpr UBaseType_t kControlPriority = 10;  // above loop() (1), below esp_timer (22)
  static constexpr uint32_t kControlStackBytes = 4096;

  explicit Esp32Board(const Esp32BoardConfig& config) : config_(config) {}
  Esp32Board(const Esp32Board&) = delete;
  Esp32Board& operator=(const Esp32Board&) = delete;

  /// The mutex, the E-stop and VBUS pins, the uid. Call it first in setup().
  bool begin();

  /// Start the control task: `fn(arg, 0.001f)` every kControlPeriodMs on
  /// kControlCore. Call after RoboSimDevice::begin(). false: already started,
  /// or the task couldn't be created.
  bool startControlTask(ControlFn fn, void* arg);
  ControlStats controlStats() const;

  // IBoard
  uint64_t micros() override;
  bool estopActive() override;
  const char* uid() override { return uid_; }
  bool vbus(double* volts) override;
  void lock() override;
  void unlock() override;

 private:
  static void controlTaskMain(void* self);
  void runControl();
  bool estopRaw() const;

  Esp32BoardConfig config_;
  char uid_[13] = "000000000000";

  StaticSemaphore_t mutex_storage_{};
  SemaphoreHandle_t mutex_ = nullptr;

  // E-stop debounce, touched only by the thread that calls estopActive() (poll()).
  bool estop_ = false;
  uint64_t estop_clear_since_us_ = 0;

  ControlFn control_fn_ = nullptr;
  void* control_arg_ = nullptr;
  TaskHandle_t control_task_ = nullptr;
  StaticTask_t control_tcb_{};
  StackType_t control_stack_[kControlStackBytes / sizeof(StackType_t)] = {};
  std::atomic<uint32_t> ticks_{0};
  std::atomic<uint32_t> overruns_{0};
  std::atomic<uint32_t> max_us_{0};
};

}  // namespace esp32
}  // namespace robosim
