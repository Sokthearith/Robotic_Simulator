// board_config.h: pins and parts of the Raspberry Pi Pico reference port.
//
// This is a REFERENCE BOARD WITH EXAMPLE WIRING, not anyone's PCB: a plain
// Raspberry Pi Pico on a breadboard, with
//   - a step/dir stepper driver module: a TMC2209 (standalone step/dir mode)
//     or an A4988, logic powered from the Pico's 3V3;
//   - an incremental A/B (quadrature) encoder on the motor shaft, 1000 lines
//     (4000 counts/rev), open-collector outputs pulled up to 3.3 V, e.g. an
//     Omron E6B2-CWZ6C 1000P/R;
//   - an E-stop with a normally closed contact.
// Every pin is tagged EXAMPLE WIRING, every value from a part's datasheet
// EXAMPLE PART. Check each against your own wiring and parts before you flash
// (docs/boards/rp2040-pico.md has the wiring table):
//
//   grep -n "EXAMPLE WIRING\|EXAMPLE PART" firmware/src/rp2040_pico/board_config.h
//
// The Pico's GPIOs are 3.3 V only: never connect a 5 V signal to them.
// Pin numbers are GPIO numbers ("GP2"), not the header's physical pin numbers.
//
// The gear ratio, direction and zero offset of the joint are not here: the
// firmware works at the motor shaft, and the backend's hardware profile maps
// joint to actuator (HARDWARE_ABSTRACTION.md §4).
#pragma once

#include <stdint.h>

#include <boards/rp2040/Rp2040Port.h>

namespace board {

// ---- identity (HELLO_ACK) ------------------------------------------------------
constexpr const char* kDeviceName = "robosim-rp2040";
constexpr const char* kBoardName = "rpi-pico";
constexpr const char* kFwVersion = "0.1.0";  // the RoboSimDevice library version

// ---- host link -----------------------------------------------------------------------
// The Pico's own USB port (USB CDC, `Serial`): no USB-serial chip, no baud rate
// (the number given to Serial.begin() is ignored). VID:PID 2E8A:000A.
constexpr uint32_t kBaud = 921600;  // ignored on USB CDC; kept for a UART build

// ---- channel 0: stepper driver -------------------------------------------------
// Driver: a TMC2209 module in step/dir mode, or an A4988 module.  EXAMPLE PART
// EN must be held at its inactive level (HIGH for both drivers) by a 4.7 kΩ
// pull-up to 3V3: from reset until setup() runs, the RP2040's pins are inputs
// with a weak pull-down, which on its own would enable the driver (SAFETY.md rule 1).
constexpr int kStepPin = 2;                // GP2  -> driver STEP   EXAMPLE WIRING
constexpr int kDirPin = 3;                 // GP3  -> driver DIR    EXAMPLE WIRING
constexpr int kEnPin = 4;                  // GP4  -> driver EN     EXAMPLE WIRING
constexpr bool kEnActiveHigh = false;      // EN low = driver on    EXAMPLE PART
constexpr bool kDirInvert = false;         // which way is forward  EXAMPLE WIRING
constexpr uint32_t kMaxStepRate = 20000;   // steps/s               EXAMPLE PART
constexpr uint32_t kDirSetupUs = 5;        // DIR-to-STEP setup (A4988: 0.2 µs)  EXAMPLE PART
constexpr float kStepPulseUs = 1.0f;       // min STEP high (A4988: 1 µs; TMC2209: 0.1 µs)  EXAMPLE PART

// ---- channel 0: motor ------------------------------------------------------------
constexpr uint32_t kStepsPerRev = 200;  // a 1.8° motor  EXAMPLE PART
constexpr uint32_t kMicrosteps = 16;    // as set on the driver's MS pins  EXAMPLE PART

// ---- channel 0: encoder ----------------------------------------------------------
// Encoder: 1000 lines, open-collector A/B pulled up to 3.3 V.  EXAMPLE PART
// A and B must be two consecutive GPIOs (B = A + 1): the PIO program reads both at once.
constexpr int kEncoderPinA = 6;              // GP6  <- encoder A  EXAMPLE WIRING
constexpr int kEncoderPinB = 7;              // GP7  <- encoder B  EXAMPLE WIRING
constexpr uint32_t kEncoderCpr = 4000;       // counts/rev after x4  EXAMPLE PART
constexpr bool kEncoderInvert = false;       // counts up when the motor steps forward  EXAMPLE WIRING
constexpr bool kEncoderPullups = true;       // internal ~50 kΩ; add 2.2–4.7 kΩ to 3V3  EXAMPLE WIRING
constexpr float kEncoderMaxRevPerS = 50.0f;  // faster = an implausible jump  EXAMPLE PART

// ---- channel 0: control ------------------------------------------------------------
// The following-error threshold at the motor shaft (rad); above it the
// channel disables and latches FOLLOWING_ERROR (SAFETY.md rule 6).
constexpr float kFollowingErrorRad = 0.5f;

// ---- E-stop input --------------------------------------------------------------------
// Wiring: the E-stop's normally closed contact between this pin and GND, with
// a pull-up. Running = LOW. Pressed, or a wire broken or unplugged = HIGH =
// E-stop. The E-stop must also cut motor power in hardware (SAFETY.md §1).
constexpr int kEstopPin = 15;             // GP15 <- E-stop NC contact to GND  EXAMPLE WIRING
constexpr bool kEstopActiveHigh = true;   // NC contact to GND  EXAMPLE WIRING
constexpr bool kEstopPullup = true;       // internal ~50 kΩ; an external 4.7 kΩ to 3V3 is better  EXAMPLE WIRING
constexpr uint32_t kEstopReleaseMs = 50;  // contact bounce on release

// ---- bus voltage (STATUS vbus) ---------------------------------------------------------
constexpr int kVbusPin = -1;         // not measured; e.g. GP26 (ADC0) with a divider  EXAMPLE WIRING
constexpr float kVbusScale = 11.0f;  // (100 kΩ + 10 kΩ) / 10 kΩ: up to 36 V on a 3.3 V ADC  EXAMPLE WIRING

// ---- the structures the port takes ------------------------------------------------------

inline robosim::rp2040::PioStepConfig motor0() {
  robosim::rp2040::PioStepConfig c;
  c.step_pin = kStepPin;
  c.dir_pin = kDirPin;
  c.en_pin = kEnPin;
  c.en_active_high = kEnActiveHigh;
  c.dir_invert = kDirInvert;
  c.max_step_rate = kMaxStepRate;
  c.dir_setup_us = kDirSetupUs;
  c.pulse_us = kStepPulseUs;
  c.steps_per_rev = kStepsPerRev;
  c.microsteps = kMicrosteps;
  return c;
}

inline robosim::rp2040::PioQuadratureConfig encoder0() {
  robosim::rp2040::PioQuadratureConfig c;
  c.pin_a = kEncoderPinA;
  c.pin_b = kEncoderPinB;
  c.cpr = kEncoderCpr;
  c.invert = kEncoderInvert;
  c.pullups = kEncoderPullups;
  c.max_rev_per_s = kEncoderMaxRevPerS;
  return c;
}

inline robosim::rp2040::Rp2040BoardConfig boardConfig() {
  robosim::rp2040::Rp2040BoardConfig c;
  c.estop_pin = kEstopPin;
  c.estop_active_high = kEstopActiveHigh;
  c.estop_pullup = kEstopPullup;
  c.estop_release_ms = kEstopReleaseMs;
  c.vbus_pin = kVbusPin;
  c.vbus_scale = kVbusScale;
  return c;
}

}  // namespace board
