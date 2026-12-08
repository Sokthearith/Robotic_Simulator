// ArduinoBoard: IBoard for an Arduino-compatible board (HARDWARE_ABSTRACTION.md
// §6), plus the control-loop pacing. Plain Arduino API, except the Timer1
// interrupt on AVR (below), which has a portable fallback.
//
// - micros(): Arduino's 32-bit micros() extended to 64 bits. The 32-bit
//   value wraps every ~71.6 minutes; each wrap is counted when micros() is
//   called, so call it at least once per wrap (poll() calls it every pass).
//   Call it from loop() only: the extension isn't interrupt-safe.
// - uid(): a compile-time string (ArduinoBoardConfig::uid), or on AVR an id
//   stored in the EEPROM, when `uid_eeprom_addr` is set and holds one
//   (1 to 16 characters of [0-9A-Za-z_-], then a 0 byte). An ATmega2560 has
//   no factory serial number, so this is how two boards get told apart.
// - estopActive(): a digital input, fail-safe like Esp32Board's: normally
//   closed to GND with INPUT_PULLUP, active HIGH; becoming active is never
//   delayed, a release must hold for `estop_release_ms`.
// - vbus(): analogRead() through a divider, when a pin is configured.
//
// Control pacing: startControl(fn, arg) calls `fn(arg, dt)` at
// `control_hz` (ArduinoBoardConfig), two ways:
//
// 1. AVR (Uno-class and Mega-class chips, ROBOSIM_ARDUINO_TIMER1 = 1): the
//    Timer1 compare-match interrupt, in CTC mode with a /8 prescaler. The ISR
//    masks its own interrupt, turns interrupts back on and runs the tick, so
//    the encoder and UART interrupts keep running during a tick (a tick takes
//    hundreds of µs on a 16 MHz AVR; at 500 kbaud a byte arrives every 20 µs).
//    A tick that runs past its period skips the missed tick (overruns) rather
//    than run back to back: loop() always gets the CPU between ticks, so the
//    protocol watchdog keeps working.
//    lock() from loop() masks the Timer1 interrupt (OCIE1A), so a tick can't
//    start while poll() touches the channels; every other interrupt keeps
//    running. lock() inside the tick is a no-op (the tick already excludes
//    loop(): one core). That is the one-lock rule of Device.h on a
//    single-core board: the lock excludes the control context.
//    Timer1's PWM pins (Mega: 11, 12; Uno: 9, 10) can't be used for
//    analogWrite() in this mode; PwmHBridgeMotor::begin() refuses them.
// 2. Any other board, or with -D ROBOSIM_ARDUINO_CONTROL_IN_LOOP=1: call
//    pollControl() from loop(); it runs the tick when `micros()` says it is
//    due, and skips ticks it missed. Both run on one thread: lock() is a
//    no-op. The tick's timing then depends on how long poll() takes.
//
// Board setup order (src/arduino_mega2560/main.cpp): motors begin() first
// (driver off), then this begin(), Serial, the device, then startControl().
#pragma once

#if !defined(ARDUINO)
#error "boards/arduino needs the Arduino core (PlatformIO env arduino_mega2560)"
#endif

#include <Arduino.h>
#include <stdint.h>

#include "../../device/IBoard.h"

/// 1: the control tick runs from the Timer1 interrupt (AVR only); 0: from
/// loop(), through pollControl().
#if !defined(ROBOSIM_ARDUINO_CONTROL_IN_LOOP) && defined(__AVR__) && defined(TIMSK1) && \
    defined(OCIE1A) && defined(TCCR1B) && defined(WGM12)
#define ROBOSIM_ARDUINO_TIMER1 1
#else
#define ROBOSIM_ARDUINO_TIMER1 0
#endif

namespace robosim {
namespace arduino {

/// Pins and settings of the board. A pin of -1 means "not fitted".
struct ArduinoBoardConfig {
  /// The E-stop input pin, or -1 for none (estopActive() is then always false).
  int estop_pin = -1;
  /// The level that means "E-stop active". Fail-safe wiring is a normally
  /// closed contact to GND with a pull-up: running = LOW; pressed, or a wire
  /// broken or unplugged = HIGH. So the safe default is active HIGH.
  bool estop_active_high = true;
  /// INPUT_PULLUP (about 20-50 kΩ on an AVR) instead of INPUT.
  bool estop_pullup = true;
  /// The input must read inactive for this long before the E-stop counts as
  /// released. Becoming active is never delayed.
  uint32_t estop_release_ms = 50;

  /// HELLO_ACK `uid` when the EEPROM holds none. Must outlive the board.
  const char* uid = "0";
  /// AVR only: the EEPROM address of a stored uid, or -1 to use `uid` only.
  int uid_eeprom_addr = -1;

  /// The bus-voltage analog pin (e.g. A0), or -1 when not measured.
  int vbus_pin = -1;
  /// Bus volts per volt at the pin (the divider ratio, e.g. (100k + 10k) / 10k = 11).
  float vbus_scale = 1.0f;
  /// The ADC reference (V) and full-scale reading: 5 V and 1023 on a 5 V AVR.
  float adc_ref_volts = 5.0f;
  uint16_t adc_max = 1023;

  /// The control rate (Hz), kMinControlHz..kMaxControlHz. Report the same
  /// number as `max_rate_hz` in CAPABILITIES.
  uint16_t control_hz = 1000;
};

/// The control tick's timing, for diagnostics.
struct ControlStats {
  uint32_t ticks;     ///< ticks run so far
  uint32_t overruns;  ///< ticks skipped because the one before ran too long or too late
  uint32_t max_us;    ///< the longest tick, from its due time to its end (µs)
};

class ArduinoBoard : public IBoard {
 public:
  /// The control function: `arg` as given, `dt` the period in seconds.
  using ControlFn = void (*)(void* arg, float dt);

  static constexpr uint16_t kMinControlHz = 50;
  static constexpr uint16_t kMaxControlHz = 2000;
  /// The control tick runs from the Timer1 interrupt (true) or from pollControl().
  static constexpr bool kTimerControl = ROBOSIM_ARDUINO_TIMER1 != 0;
  /// Longest uid, from the EEPROM.
  static constexpr uint8_t kMaxUidLength = 16;

  explicit ArduinoBoard(const ArduinoBoardConfig& config) : config_(config) {}
  ArduinoBoard(const ArduinoBoard&) = delete;
  ArduinoBoard& operator=(const ArduinoBoard&) = delete;

  /// The E-stop and VBUS pins, the uid. Call it in setup(), after the motors'
  /// begin(). false: `control_hz` is out of range.
  bool begin();

  /// Start the control tick: `fn(arg, 1 / control_hz)` at `control_hz`. Call
  /// after RoboSimDevice::begin(). false: already started, begin() failed or
  /// wasn't called, or `fn` is null. Only one ArduinoBoard can run it.
  bool startControl(ControlFn fn, void* arg);
  /// From loop(), every pass. With the Timer1 tick it does nothing; otherwise
  /// it runs the tick when it is due.
  void pollControl();
  ControlStats controlStats() const;
  uint16_t controlHz() const { return config_.control_hz; }

  // IBoard
  uint64_t micros() override;
  bool estopActive() override;
  const char* uid() override { return uid_; }
  bool vbus(double* volts) override;
  void lock() override;
  void unlock() override;

  /// The Timer1 interrupt's work. Called by the ISR only: don't call it.
  void onControlInterrupt();

 private:
  bool estopRaw() const;
  void readUid();

  ArduinoBoardConfig config_;
  char uid_[kMaxUidLength + 1] = "0";
  bool begun_ = false;

  // micros() extended to 64 bits (loop() only).
  uint32_t last_micros_ = 0;
  uint32_t micros_high_ = 0;

  // E-stop debounce (loop() only).
  bool estop_ = false;
  uint32_t estop_clear_since_ms_ = 0;

  ControlFn control_fn_ = nullptr;
  void* control_arg_ = nullptr;
  float control_dt_ = 0.001f;
  uint32_t period_us_ = 1000;
  uint32_t next_due_us_ = 0;  // pollControl()

  // Shared with the control interrupt (read with it masked).
  volatile bool in_control_ = false;
  volatile uint32_t ticks_ = 0;
  volatile uint32_t overruns_ = 0;
  volatile uint32_t max_us_ = 0;
};

}  // namespace arduino
}  // namespace robosim
