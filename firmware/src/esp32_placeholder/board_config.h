// board_config.h: pins and parts of the placeholder ESP32 board.
//
// The real custom PCB's facts are NOT known yet (status board, NEEDS_HUMAN):
// MCU module, pin map, stepper driver, encoder part and CPR, motor steps/rev,
// microstepping, E-stop input. Every value below that stands in for one of
// them carries the placeholder tag; this lists them all (27 here):
//
//   grep -rn "PLACEHOLDER (NEEDS_HUMAN)" firmware/
//
// Replace each one with the real value before flashing a board with a motor on
// it (docs/HARDWARE_TESTS.md), and keep profiles/placeholder_esp32.yaml in step
// (the host also sends steps_per_rev, microsteps and cpr in CONFIGURE_JOINT).
//
// The gear ratio, direction and zero offset of the joint are not here: the
// firmware works at the motor shaft, and the backend's hardware profile maps
// joint to actuator (HARDWARE_ABSTRACTION.md §4).
#pragma once

#include <stdint.h>

#include <boards/esp32/Esp32Port.h>

namespace board {

// ---- identity (HELLO_ACK) ------------------------------------------------------
constexpr const char* kDeviceName = "robosim-esp32";
constexpr const char* kBoardName = "placeholder-esp32";
constexpr const char* kFwVersion = "0.1.0";  // the RoboSimDevice library version

// ---- MCU and host link -----------------------------------------------------------
// MCU: an ESP32-WROOM-32 module on a generic "esp32dev" board.  PLACEHOLDER (NEEDS_HUMAN)
// Host link: UART0 (TX GPIO1, RX GPIO3) through the board's USB-serial chip
// (a CP2102, VID:PID 10C4:EA60, as in the profile).  PLACEHOLDER (NEEDS_HUMAN)
constexpr uint32_t kBaud = 921600;  // the protocol's default speed
constexpr size_t kRxBufferBytes = 4096;  // several 512-byte lines between two polls
constexpr size_t kTxBufferBytes = 4096;  // writes don't wait for the wire

// ---- Wi-Fi host link (env esp32_placeholder_wifi, ROBOSIM_WIFI=1) -----------------
// The protocol goes over TCP instead of the UART, which then carries only
// "#" debug lines. The network name and password live in wifi_secrets.h
// (git-ignored; copy wifi_secrets.example.h), never here.
constexpr uint16_t kTcpPort = 5757;  // the protocol's default port (ADR-0010)

// ---- channel 0: stepper driver -------------------------------------------------
// Driver: a generic step/dir driver (A4988, DRV8825 or TMC2209 in step/dir mode).  PLACEHOLDER (NEEDS_HUMAN)
// The PCB must hold EN at its inactive level with a resistor: the pin floats
// from reset until setup() runs (SAFETY.md rule 1).
constexpr int kStepPin = 26;              // PLACEHOLDER (NEEDS_HUMAN)
constexpr int kDirPin = 27;               // PLACEHOLDER (NEEDS_HUMAN)
constexpr int kEnPin = 25;                // PLACEHOLDER (NEEDS_HUMAN)
constexpr bool kEnActiveHigh = false;     // EN low = driver on  PLACEHOLDER (NEEDS_HUMAN)
constexpr bool kDirInvert = false;        // PLACEHOLDER (NEEDS_HUMAN)
constexpr uint32_t kMaxStepRate = 20000;  // steps/s  PLACEHOLDER (NEEDS_HUMAN)
constexpr uint32_t kDirSetupUs = 5;       // DIR-to-STEP setup time  PLACEHOLDER (NEEDS_HUMAN)

// ---- channel 0: motor ------------------------------------------------------------
constexpr uint32_t kStepsPerRev = 200;  // a 1.8° motor  PLACEHOLDER (NEEDS_HUMAN)
constexpr uint32_t kMicrosteps = 16;    // as set on the driver  PLACEHOLDER (NEEDS_HUMAN)

// ---- channel 0: encoder ----------------------------------------------------------
// Encoder: an incremental A/B encoder, 1000 lines, on the motor shaft.  PLACEHOLDER (NEEDS_HUMAN)
constexpr int kEncoderPinA = 32;           // PLACEHOLDER (NEEDS_HUMAN)
constexpr int kEncoderPinB = 33;           // PLACEHOLDER (NEEDS_HUMAN)
constexpr uint32_t kEncoderCpr = 4000;     // counts/rev after x4  PLACEHOLDER (NEEDS_HUMAN)
constexpr bool kEncoderInvert = false;     // counts up when the motor steps forward  PLACEHOLDER (NEEDS_HUMAN)
constexpr bool kEncoderPullups = true;     // open-collector outputs  PLACEHOLDER (NEEDS_HUMAN)
constexpr uint32_t kEncoderGlitchNs = 1000;  // PLACEHOLDER (NEEDS_HUMAN)
constexpr float kEncoderMaxRevPerS = 50.0f;  // faster = an implausible jump  PLACEHOLDER (NEEDS_HUMAN)

// ---- channel 0: control ------------------------------------------------------------
// The following-error threshold at the motor shaft (rad); above it the
// channel disables and latches FOLLOWING_ERROR (SAFETY.md rule 6).
constexpr float kFollowingErrorRad = 0.5f;  // PLACEHOLDER (NEEDS_HUMAN)

// ---- E-stop input --------------------------------------------------------------------
// Wiring: the E-stop's normally closed contact between this pin and GND, with
// a pull-up. Running = LOW. Pressed, or a wire broken or unplugged = HIGH =
// E-stop. The E-stop must also cut motor power in hardware (SAFETY.md §1).
constexpr int kEstopPin = 13;              // PLACEHOLDER (NEEDS_HUMAN)
constexpr bool kEstopActiveHigh = true;    // NC contact to GND  PLACEHOLDER (NEEDS_HUMAN)
constexpr bool kEstopPullup = true;        // internal; an external 4.7 kΩ is better  PLACEHOLDER (NEEDS_HUMAN)
constexpr uint32_t kEstopReleaseMs = 50;   // contact bounce on release  PLACEHOLDER (NEEDS_HUMAN)

// ---- bus voltage (STATUS vbus) ---------------------------------------------------------
constexpr int kVbusPin = -1;          // not measured; e.g. GPIO 36 with a divider  PLACEHOLDER (NEEDS_HUMAN)
constexpr float kVbusScale = 11.0f;   // (100 kΩ + 10 kΩ) / 10 kΩ  PLACEHOLDER (NEEDS_HUMAN)

// ---- the structures the port takes ------------------------------------------------------

inline robosim::esp32::StepDirConfig motor0() {
  robosim::esp32::StepDirConfig c;
  c.step_pin = kStepPin;
  c.dir_pin = kDirPin;
  c.en_pin = kEnPin;
  c.en_active_high = kEnActiveHigh;
  c.dir_invert = kDirInvert;
  c.max_step_rate = kMaxStepRate;
  c.dir_setup_us = kDirSetupUs;
  c.steps_per_rev = kStepsPerRev;
  c.microsteps = kMicrosteps;
  return c;
}

inline robosim::esp32::QuadratureConfig encoder0() {
  robosim::esp32::QuadratureConfig c;
  c.pin_a = kEncoderPinA;
  c.pin_b = kEncoderPinB;
  c.cpr = kEncoderCpr;
  c.invert = kEncoderInvert;
  c.pullups = kEncoderPullups;
  c.glitch_ns = kEncoderGlitchNs;
  c.max_rev_per_s = kEncoderMaxRevPerS;
  return c;
}

inline robosim::esp32::Esp32BoardConfig boardConfig() {
  robosim::esp32::Esp32BoardConfig c;
  c.estop_pin = kEstopPin;
  c.estop_active_high = kEstopActiveHigh;
  c.estop_pullup = kEstopPullup;
  c.estop_release_ms = kEstopReleaseMs;
  c.vbus_pin = kVbusPin;
  c.vbus_scale = kVbusScale;
  return c;
}

}  // namespace board
