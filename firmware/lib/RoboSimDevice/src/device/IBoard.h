// IBoard: what the device needs from the board it runs on
// (HARDWARE_ABSTRACTION.md §6): a clock, the E-stop input, a unique id, the
// bus voltage, and the lock that makes poll() and controlTick() safe on two
// threads. Pins and drivers stay in the board port; the device never sees them.
//
// Implementations: Esp32Board (P3-T5), the PC build's board (P3-T4), and a
// fake board with a settable clock in the tests.
#pragma once

#include <stdint.h>

namespace robosim {

class IBoard {
 public:
  virtual ~IBoard() = default;

  /// Monotonic time in microseconds since any fixed point. Must not wrap
  /// (64 bits: on an ESP32 use esp_timer_get_time(), not Arduino's 32-bit micros()).
  virtual uint64_t micros() = 0;

  /// The hardware E-stop input: true while it is pressed. Read by poll().
  /// The default is a board without one. The input must also cut motor power
  /// in hardware (SAFETY.md §1); the device latches ESTOP and reports it.
  virtual bool estopActive() { return false; }

  /// A unique id for HELLO_ACK `uid` (e.g. the MAC address in hex). Must stay
  /// valid for the device's lifetime.
  virtual const char* uid() { return "0"; }

  /// The bus voltage for STATUS `vbus`, when the board measures it.
  virtual bool vbus(double* volts) {
    (void)volts;
    return false;
  }

  /// The channel lock (threading contract, see device/Device.h).
  /// controlTick() holds it for a whole tick; poll() holds it around every
  /// access to the channels, never across a transport write. It is never
  /// taken twice by the same caller (no recursion needed). A board that calls
  /// poll() and controlTick() from the same thread leaves both as no-ops; one
  /// that runs the control loop in another task (an RTOS task on another
  /// core) implements them with a mutex. Never call them from an ISR.
  virtual void lock() {}
  virtual void unlock() {}
};

/// Holds the board's lock for a scope.
class BoardLock {
 public:
  explicit BoardLock(IBoard& board) : board_(board) { board_.lock(); }
  ~BoardLock() { board_.unlock(); }
  BoardLock(const BoardLock&) = delete;
  BoardLock& operator=(const BoardLock&) = delete;

 private:
  IBoard& board_;
};

}  // namespace robosim
