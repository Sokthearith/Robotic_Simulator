// Stm32Board: IBoard for an STM32 on the Arduino core stm32duino
// (HARDWARE_ABSTRACTION.md §6), plus the 1 kHz control interrupt. Written for
// the Nucleo-F446RE reference port (P4-T5); nothing in it is F446-only.
//
// - micros(): the core's 32-bit micros(), extended to 64 bits in software
//   (it wraps every 71 minutes; poll() reads the clock far more often).
// - uid(): the 96-bit factory unique id (UID_BASE), as 24 hex digits.
// - estopActive(): a digital input, fail-safe like the ESP32 port's
//   (normally closed to GND, pull-up, active HIGH; see Stm32BoardConfig).
// - vbus(): an ADC pin through a divider, when one is configured.
// - startControlTask(): a HardwareTimer update interrupt at 1 kHz that calls
//   the control function, normally RoboSimDevice::controlTick().
//
// The lock, on a single core with no RTOS. poll() runs in thread mode (the
// Arduino loop()); controlTick() runs inside the control timer's interrupt.
// So "holding the lock" means "the control interrupt can't run":
// - lock() from thread mode masks the control timer's interrupt in the NVIC
//   (NVIC_DisableIRQ, then DSB/ISB so it takes effect before the next
//   instruction); unlock() unmasks it. A tick that falls due meanwhile stays
//   pending and runs as soon as unlock() is called: late, not lost (unless
//   poll() held the lock for over a whole period, 1 ms).
// - lock() and unlock() called from an interrupt do nothing. The only
//   interrupt that calls them is the control tick itself: the library's
//   RoboSimDevice::controlTick() takes the board lock for the whole tick, and
//   inside that interrupt the channels are already exclusive (thread mode
//   can't run, and nothing else touches them).
//   DEVIATION from HARDWARE_ABSTRACTION.md §6 ("never call lock()/unlock()
//   from an interrupt"): here controlTick(), and so lock(), runs in an ISR by
//   design. It is safe because of the check above (__get_IPSR() != 0), and
//   because no other interrupt touches the channels.
//
// Interrupt priorities (stm32duino's defaults, lower number = more urgent):
//   0   SysTick (HAL tick, millis(), micros())
//   1   USART2 (Serial, the ST-LINK virtual COM port): bytes keep arriving
//       during a control tick
//   14  the control timer (TIM_IRQ_PRIO): preempts loop() only
// The step pulses and the encoder count in timer hardware: no interrupt.
#pragma once

#if !defined(ARDUINO_ARCH_STM32)
#error "boards/stm32 builds only for an STM32 with stm32duino (PlatformIO env stm32_nucleo_f446re)"
#endif

#include <Arduino.h>
#include <HardwareTimer.h>
#include <stdint.h>

#include "../../device/IBoard.h"

namespace robosim {
namespace stm32 {

/// Pins and wiring of the board. A pin of -1 means "not fitted".
struct Stm32BoardConfig {
  /// The E-stop input pin, or -1 for none (estopActive() is then always false).
  int estop_pin = -1;
  /// The level that means "E-stop active". Fail-safe wiring is a normally
  /// closed contact to GND with a pull-up: running = LOW; pressed, or a wire
  /// broken or unplugged = HIGH. So the safe default is active HIGH.
  bool estop_active_high = true;
  /// Turn on the internal pull-up (about 40 kΩ on an STM32F4).
  bool estop_pullup = true;
  /// The input must read inactive for this long before the E-stop counts as
  /// released. Becoming active is never delayed.
  uint32_t estop_release_ms = 50;
  /// The bus-voltage ADC pin (e.g. A0), or -1 when not measured.
  int vbus_pin = -1;
  /// Bus volts per volt at the pin (the divider ratio, e.g. (100k + 10k) / 10k = 11).
  float vbus_scale = 1.0f;
  /// The ADC reference (V): VDDA, 3.3 V on a Nucleo.
  float vbus_vref = 3.3f;
  /// The timer whose update interrupt runs the control tick. It must have an
  /// interrupt line of its own (NVIC masking is per line): TIM7 on an F446.
  /// stm32duino's Servo library also uses TIM7 (TIMER_SERVO): don't use both.
  TIM_TypeDef* control_timer = TIM7;
  /// The control interrupt's preemption priority (0 = most urgent). Keep it
  /// below (a larger number than) the serial port's, 1.
  uint32_t control_priority = 14;
};

/// The control interrupt's timing, for diagnostics.
struct ControlStats {
  uint32_t ticks;     ///< calls so far
  uint32_t overruns;  ///< ticks that took longer than the period
  uint32_t max_us;    ///< the longest tick (µs, from the CPU cycle counter)
};

class Stm32Board : public IBoard {
 public:
  /// The control function: `arg` as given, `dt` the period in seconds.
  using ControlFn = void (*)(void* arg, float dt);

  static constexpr uint32_t kControlHz = 1000;  // 1 kHz

  explicit Stm32Board(const Stm32BoardConfig& config) : config_(config) {}
  Stm32Board(const Stm32Board&) = delete;
  Stm32Board& operator=(const Stm32Board&) = delete;

  /// The E-stop and VBUS pins, the uid, the cycle counter. Call it early in
  /// setup(), after the motors' begin().
  bool begin();

  /// Start the control interrupt: `fn(arg, 0.001f)` every 1 ms. Call after
  /// RoboSimDevice::begin(). false: already started, or no function.
  bool startControlTask(ControlFn fn, void* arg);
  ControlStats controlStats() const;

  // IBoard
  uint64_t micros() override;
  bool estopActive() override;
  const char* uid() override { return uid_; }
  bool vbus(double* volts) override;
  /// Masks the control interrupt (thread mode); nothing inside an interrupt.
  void lock() override;
  void unlock() override;

 private:
  void onTick();
  bool estopRaw() const;

  Stm32BoardConfig config_;
  char uid_[25] = "000000000000000000000000";

  // micros() extension: the last 32-bit reading and the wraps so far.
  uint32_t micros_last_ = 0;
  uint32_t micros_high_ = 0;

  // E-stop debounce, touched only by the thread that calls estopActive() (poll()).
  bool estop_ = false;
  uint64_t estop_clear_since_us_ = 0;

  HardwareTimer timer_;
  IRQn_Type irq_ = static_cast<IRQn_Type>(0);
  bool started_ = false;
  ControlFn control_fn_ = nullptr;
  void* control_arg_ = nullptr;
  uint32_t cycles_per_us_ = 1;
  // Written only by the control interrupt; 32-bit reads are atomic.
  volatile uint32_t ticks_ = 0;
  volatile uint32_t overruns_ = 0;
  volatile uint32_t max_cycles_ = 0;
};

}  // namespace stm32
}  // namespace robosim
