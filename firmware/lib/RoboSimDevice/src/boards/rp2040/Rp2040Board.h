// Rp2040Board: IBoard for an RP2040 (HARDWARE_ABSTRACTION.md §6), plus the
// 1 kHz control loop on core 1.
//
// - micros(): time_us_64(), the 64-bit microsecond timer; never wraps.
// - uid(): the 64-bit unique id of the board's flash chip
//   (pico_get_unique_board_id), as 16 hex digits.
// - estopActive(): a digital input, fail-safe (see Rp2040BoardConfig::estop_*).
// - vbus(): an ADC pin (GP26–GP28) through a divider, when one is configured.
// - lock()/unlock(): a pico-sdk mutex_t. The library never takes the lock
//   twice from the same caller (IBoard), so it needn't be recursive. Never
//   from an interrupt.
// - The control loop: controlTick(0.001f) every 1000 µs on core 1.
//
// Why setup1()/loop1() and not multicore_launch_core1() inside this class:
// arduino-pico starts core 1 itself when the sketch defines setup1() or
// loop1(), and only then prepares it: core 1's C library state (errno and
// the other re-entrant state of newlib), the inter-core FIFO that
// rp2040.idleOtherCore() uses (flash writes, the BOOTSEL button), and its
// SysTick. Launching core 1 from a library class would skip all of that. So
// the sketch adds one line:
//
//     void loop1() { picoboard.runControlCore(); }   // never returns
//
// and calls startControlTask() at the end of setup() as on the ESP32. Core 1
// starts before setup() runs; runControlCore() waits until startControlTask().
//
// Pacing: busy_wait_until() on an absolute deadline that moves 1000 µs a
// tick, so ticks don't drift. Core 1 does nothing else, so it spins. A tick
// that starts late runs at once and the next deadline stays on the grid; more
// than kMaxCatchUp ticks behind, the grid restarts from now (as the ESP32's
// vTaskDelayUntil, late ticks run back to back to catch up).
// Jitter, by reasoning (not yet measured on a board): the wait ends within
// about 1 µs of the deadline (the timer counts whole microseconds), plus a
// flash cache miss or two (the code runs from flash: ~1 µs each). Inside the
// tick, controlTick() may wait for the lock while poll() on core 0 holds it
// around one channel access (tens of µs at most); that shows in the tick's
// length, not its start. controlStats() measures both on the board:
// max_late_us (start after the deadline) and max_us / overruns (length).
//
// Core 1 runs on the pico-sdk's core-1 stack (2 KB in SCRATCH_X); a tick
// is shallow (the channels' update and PID). Don't write flash (EEPROM,
// LittleFS) while a channel is enabled: arduino-pico then pauses core 1
// (rp2040.idleOtherCore()), and with it the control loop.
//
// Threads on the Pico (src/rp2040_pico/main.cpp):
//   core 0  loop(): RoboSimDevice::poll(); the USB stack's interrupts
//   core 1  loop1(): runControlCore(): RoboSimDevice::controlTick(0.001f)
//   PIO     step pulses (PioStepMotor) and encoder counts (PioQuadratureEncoder):
//           no CPU time, no interrupts
#pragma once

#if !defined(ARDUINO_ARCH_RP2040)
#error "boards/rp2040 builds only for an RP2040 (PlatformIO env rp2040_pico)"
#endif

#include <pico/mutex.h>
#include <stdint.h>

#include <atomic>

#include "../../device/IBoard.h"

namespace robosim {
namespace rp2040 {

/// Pins and wiring of the board. A pin of -1 means "not fitted".
struct Rp2040BoardConfig {
  /// The E-stop input pin, or -1 for none (estopActive() is then always false).
  int estop_pin = -1;
  /// The level that means "E-stop active". Fail-safe wiring is a normally
  /// closed contact to GND with a pull-up: running = LOW; pressed, or a wire
  /// broken or unplugged = HIGH. So the safe default is active HIGH.
  bool estop_active_high = true;
  /// Turn on the RP2040's internal pull-up (about 50 kΩ).
  bool estop_pullup = true;
  /// The input must read inactive for this long before the E-stop counts as
  /// released. Becoming active is never delayed.
  uint32_t estop_release_ms = 50;
  /// The bus-voltage ADC pin (GP26, GP27 or GP28), or -1 when not measured.
  int vbus_pin = -1;
  /// Bus volts per volt at the pin (the divider ratio, e.g. (100k + 10k) / 10k = 11).
  float vbus_scale = 1.0f;
};

/// The control loop's timing, for diagnostics.
struct ControlStats {
  uint32_t ticks;        ///< calls so far
  uint32_t overruns;     ///< ticks that took longer than the period
  uint32_t max_us;       ///< the longest tick (µs)
  uint32_t max_late_us;  ///< the latest start after its deadline (µs): the jitter
};

class Rp2040Board : public IBoard {
 public:
  /// The control function: `arg` as given, `dt` the period in seconds.
  using ControlFn = void (*)(void* arg, float dt);

  static constexpr uint32_t kControlPeriodUs = 1000;  // 1 kHz
  /// More ticks behind than this: drop them and restart the grid from now.
  static constexpr uint32_t kMaxCatchUp = 10;

  explicit Rp2040Board(const Rp2040BoardConfig& config) : config_(config) {}
  Rp2040Board(const Rp2040Board&) = delete;
  Rp2040Board& operator=(const Rp2040Board&) = delete;

  /// The mutex, the E-stop and VBUS pins, the uid. Call it in setup(), on
  /// core 0, before RoboSimDevice::begin().
  bool begin();

  /// Arm the control loop: `fn(arg, 0.001f)` every kControlPeriodUs on core 1,
  /// once runControlCore() runs there. Call after RoboSimDevice::begin().
  /// false: already started, no function, or begin() not called.
  bool startControlTask(ControlFn fn, void* arg);

  /// The control loop. Call it from loop1() (core 1); it waits for
  /// startControlTask() and then never returns. Called on core 0 it returns
  /// at once and does nothing.
  void runControlCore();

  ControlStats controlStats() const;

  // IBoard
  uint64_t micros() override;
  bool estopActive() override;
  const char* uid() override { return uid_; }
  bool vbus(double* volts) override;
  void lock() override;
  void unlock() override;

 private:
  bool estopRaw() const;

  Rp2040BoardConfig config_;
  char uid_[17] = "0000000000000000";
  mutex_t mutex_{};
  bool mutex_ready_ = false;

  // E-stop debounce, touched only by the thread that calls estopActive() (poll()).
  bool estop_ = false;
  uint64_t estop_clear_since_us_ = 0;

  ControlFn control_fn_ = nullptr;
  void* control_arg_ = nullptr;
  std::atomic<bool> started_{false};
  // Written by core 1 only (a load and a store, no read-modify-write: the
  // Cortex-M0+ has no atomic increment), read by anyone.
  std::atomic<uint32_t> ticks_{0};
  std::atomic<uint32_t> overruns_{0};
  std::atomic<uint32_t> max_us_{0};
  std::atomic<uint32_t> max_late_us_{0};
};

}  // namespace rp2040
}  // namespace robosim
