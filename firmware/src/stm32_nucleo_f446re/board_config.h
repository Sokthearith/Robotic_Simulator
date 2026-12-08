// board_config.h: pins and parts of the STM32 Nucleo-F446RE reference port.
//
// This is a REFERENCE BOARD with EXAMPLE WIRING, not the owner's PCB
// (docs/PLAN-phase-4.md, "Board choices"). Every pin below is a suggestion
// that fits the F446's timers (datasheet DS10693, alternate functions;
// stm32duino's PeripheralPins.c for this variant), marked with the tag:
//
//   grep -n "EXAMPLE WIRING" firmware/src/stm32_nucleo_f446re/board_config.h
//
// Wiring table and how to build: docs/boards/stm32-nucleo-f446re.md.
// Pin names are the STM32 ones (PB10); the Arduino header name is in the
// comment (D6). Part values (rates, steps, CPR) are examples too, marked
// EXAMPLE PART: take them from your driver's and encoder's datasheets.
//
// The gear ratio, direction and zero offset of the joint are not here: the
// firmware works at the motor shaft, and the backend's hardware profile maps
// joint to actuator (HARDWARE_ABSTRACTION.md §4).
#pragma once

#include <Arduino.h>
#include <boards/stm32/Stm32Port.h>
#include <stdint.h>

namespace board {

// ---- identity (HELLO_ACK) ------------------------------------------------------
constexpr const char* kDeviceName = "robosim-stm32";
constexpr const char* kBoardName = "nucleo-f446re";
constexpr const char* kFwVersion = "0.1.0";  // the RoboSimDevice library version

// ---- MCU and host link -----------------------------------------------------------
// MCU: STM32F446RE (Cortex-M4F, 180 MHz, 128 KB RAM, 512 KB flash).
// Host link: Serial = USART2 on PA2 (TX) / PA3 (RX), wired on the Nucleo to
// the ST-LINK's virtual COM port: the same USB cable that powers and flashes
// the board. Fixed by the board, not a wiring choice. The receive and send
// buffers are set in platformio.ini (SERIAL_RX/TX_BUFFER_SIZE).
constexpr uint32_t kBaud = 921600;  // the protocol's default speed

// ---- channel 0: stepper driver -------------------------------------------------
// Driver: a common step/dir driver, e.g. a TMC2209 in step/dir mode or an
// A4988 (both: EN low = driver on). Add a 10 kΩ pull-up from EN to the
// driver's logic supply: the pin floats from reset until setup() runs
// (SAFETY.md rule 1).
// STEP must be a channel of a 32-bit timer (TIM2 or TIM5): PB10 is TIM2_CH3.
constexpr int kStepPin = PB10;            // D6, TIM2_CH3 → driver STEP  EXAMPLE WIRING
constexpr int kDirPin = PA8;              // D7 → driver DIR  EXAMPLE WIRING
constexpr int kEnPin = PA9;               // D8 → driver EN  EXAMPLE WIRING
constexpr bool kEnActiveHigh = false;     // EN low = driver on (TMC2209, A4988)  EXAMPLE PART
constexpr bool kDirInvert = false;        // flip if the motor turns the wrong way  EXAMPLE WIRING
constexpr uint32_t kMaxStepRate = 20000;  // steps/s  EXAMPLE PART
constexpr uint32_t kDirSetupUs = 5;       // DIR-to-STEP setup time (A4988: 0.2 µs)  EXAMPLE PART

// ---- channel 0: motor ------------------------------------------------------------
constexpr uint32_t kStepsPerRev = 200;  // a 1.8° motor  EXAMPLE PART
constexpr uint32_t kMicrosteps = 16;    // as set on the driver (MS pins)  EXAMPLE PART

// ---- channel 0: encoder ----------------------------------------------------------
// Encoder: an incremental A/B (quadrature) encoder, 1000 lines, on the motor
// shaft, with open-collector outputs pulled up to 3.3 V (the internal
// pull-ups, or better 4.7 kΩ resistors). A and B must be channels 1 and 2 of
// one timer: PB4/PB5 are TIM3_CH1/CH2 (16-bit, extended in software).
constexpr int kEncoderPinA = PB4;          // D5, TIM3_CH1 ← encoder A  EXAMPLE WIRING
constexpr int kEncoderPinB = PB5;          // D4, TIM3_CH2 ← encoder B  EXAMPLE WIRING
constexpr uint32_t kEncoderCpr = 4000;     // counts/rev after x4  EXAMPLE PART
constexpr bool kEncoderInvert = false;     // counts up when the motor steps forward  EXAMPLE WIRING
constexpr bool kEncoderPullups = true;     // open-collector outputs  EXAMPLE WIRING
// The timer's input filter: 8 samples at 90 MHz / 8, pulses under ~0.7 µs are ignored.
constexpr uint32_t kEncoderFilter = LL_TIM_IC_FILTER_FDIV8_N8;  // EXAMPLE PART
constexpr float kEncoderMaxRevPerS = 50.0f;  // faster = an implausible jump  EXAMPLE PART

// ---- channel 0: control ------------------------------------------------------------
// The following-error threshold at the motor shaft (rad); above it the
// channel disables and latches FOLLOWING_ERROR (SAFETY.md rule 6).
constexpr float kFollowingErrorRad = 0.5f;  // EXAMPLE PART

// ---- E-stop input --------------------------------------------------------------------
// Wiring: the E-stop's normally closed contact between this pin and GND, with
// a pull-up. Running = LOW. Pressed, or a wire broken or unplugged = HIGH =
// E-stop. The E-stop must also cut motor power in hardware (SAFETY.md §1).
// Not the Nucleo's blue USER button (PC13): that one is normally open.
constexpr int kEstopPin = PA10;            // D2 ← E-stop NC contact to GND  EXAMPLE WIRING
constexpr bool kEstopActiveHigh = true;    // NC contact to GND  EXAMPLE WIRING
constexpr bool kEstopPullup = true;        // internal; an external 4.7 kΩ is better  EXAMPLE WIRING
constexpr uint32_t kEstopReleaseMs = 50;   // contact bounce on release

// ---- bus voltage (STATUS vbus) ---------------------------------------------------------
constexpr int kVbusPin = -1;          // not measured; e.g. PA0 (A0) with a divider  EXAMPLE WIRING
constexpr float kVbusScale = 11.0f;   // (100 kΩ + 10 kΩ) / 10 kΩ  EXAMPLE PART

// ---- the control interrupt -------------------------------------------------------------
// TIM7: a basic timer with an interrupt line of its own (the board lock masks
// it). stm32duino's Servo library also uses TIM7: don't use both.
inline TIM_TypeDef* controlTimer() { return TIM7; }

// ---- the structures the port takes ------------------------------------------------------

inline robosim::stm32::StepDirConfig motor0() {
  robosim::stm32::StepDirConfig c;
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

inline robosim::stm32::TimerEncoderConfig encoder0() {
  robosim::stm32::TimerEncoderConfig c;
  c.pin_a = kEncoderPinA;
  c.pin_b = kEncoderPinB;
  c.cpr = kEncoderCpr;
  c.invert = kEncoderInvert;
  c.pullups = kEncoderPullups;
  c.filter = kEncoderFilter;
  c.max_rev_per_s = kEncoderMaxRevPerS;
  return c;
}

inline robosim::stm32::Stm32BoardConfig boardConfig() {
  robosim::stm32::Stm32BoardConfig c;
  c.estop_pin = kEstopPin;
  c.estop_active_high = kEstopActiveHigh;
  c.estop_pullup = kEstopPullup;
  c.estop_release_ms = kEstopReleaseMs;
  c.vbus_pin = kVbusPin;
  c.vbus_scale = kVbusScale;
  c.control_timer = controlTimer();
  return c;
}

}  // namespace board
