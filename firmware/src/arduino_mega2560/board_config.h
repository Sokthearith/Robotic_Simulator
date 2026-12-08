// board_config.h: pins and parts of the Arduino Mega 2560 example.
//
// This is a REFERENCE BOARD WITH EXAMPLE WIRING, not anyone's real robot
// (docs/PLAN-phase-4.md, "Board choices"). Every pin is a choice made for
// this example and carries the tag below; wire yours the same way, or change
// the value here and in your notes:
//
//   grep -n "EXAMPLE WIRING" firmware/src/arduino_mega2560/board_config.h
//
// The assumed parts (docs/boards/arduino-mega2560.md has the wiring table):
// - an Arduino Mega 2560 (ATmega2560, 16 MHz, 8 KB of RAM), USB to the computer;
// - an L298N dual H-bridge module (a TB6612FNG works the same way: PWMA = ENA,
//   AIN1 = IN1, AIN2 = IN2, STBY to 5 V), motor supply 12 V;
// - two 12 V DC gearmotors with a Hall quadrature encoder on the motor shaft
//   (JGB37-520 type): 11 pulses per channel per motor turn, a 30:1 gearbox;
// - an E-stop: a latching mushroom switch whose main contact cuts the L298N's
//   12 V, and whose second, normally closed contact goes to the E-stop pin.
//
// The firmware works at the GEARMOTOR'S OUTPUT SHAFT: cpr counts per output
// turn, so positions are output-shaft radians. The joint's own gear ratio,
// direction and zero offset are in the backend's hardware profile
// (HARDWARE_ABSTRACTION.md §4, §5), which also sends `cpr` in CONFIGURE_JOINT.
#pragma once

#include <stdint.h>

#include <boards/arduino/ArduinoPort.h>

namespace board {

// ---- identity (HELLO_ACK) ------------------------------------------------------
constexpr const char* kDeviceName = "robosim-mega";
constexpr const char* kBoardName = "arduino-mega2560";
constexpr const char* kFwVersion = "0.1.0";  // the RoboSimDevice library version
/// HELLO_ACK `uid` when the EEPROM holds none. Give each board its own
/// (here, or in the EEPROM at kUidEepromAddr: docs/boards/arduino-mega2560.md).
constexpr const char* kUid = "mega-0001";
constexpr int kUidEepromAddr = 0;  // 17 bytes from here; -1: never look

// ---- host link ---------------------------------------------------------------------
// USB through the board's own USB-serial chip (Serial: pins 0 and 1, don't
// wire anything else to them). 500,000 baud is exact on a 16 MHz AVR (115,200
// is 2 % off and too slow for 100 Hz telemetry). On a genuine Mega the app's
// 460,800 setting gives exactly this speed; see the board page.
constexpr uint32_t kBaud = 500000;

// ---- control and telemetry -----------------------------------------------------------
/// The control loop rate (Timer1 interrupt). A tick of two channels is
/// estimated at about 0.5 ms on the 16 MHz AVR (software floating point), so
/// 500 Hz leaves loop() (the protocol) about half the CPU. Not yet measured on
/// a board: ArduinoBoard::controlStats() does (docs/boards/arduino-mega2560.md).
constexpr uint16_t kControlHz = 500;
/// CAPABILITIES max_telemetry_hz: a TELEMETRY line every 10 ms at most.
constexpr uint32_t kMaxTelemetryHz = 100;

// ---- channel 0: motor A (L298N OUT1/OUT2) --------------------------------------------
// The L298N module's ENA jumper removed: ENA is the PWM input. With no enable
// pin, "disabled" is duty 0 with IN1 = IN2 = LOW (the motor coasts).
constexpr int kMotor0PwmPin = 6;   // L298N ENA (Timer4 PWM, ~490 Hz)  EXAMPLE WIRING
constexpr int kMotor0In1Pin = 22;  // L298N IN1  EXAMPLE WIRING
constexpr int kMotor0In2Pin = 23;  // L298N IN2  EXAMPLE WIRING
constexpr int kMotor0EnPin = -1;   // none (TB6612FNG STBY, if wired to a pin)  EXAMPLE WIRING
constexpr bool kMotor0Invert = false;  // forward = encoder counting up  EXAMPLE WIRING

// ---- channel 1: motor B (L298N OUT3/OUT4) --------------------------------------------
constexpr int kMotor1PwmPin = 7;   // L298N ENB (Timer4 PWM, ~490 Hz)  EXAMPLE WIRING
constexpr int kMotor1In1Pin = 24;  // L298N IN3  EXAMPLE WIRING
constexpr int kMotor1In2Pin = 25;  // L298N IN4  EXAMPLE WIRING
constexpr int kMotor1EnPin = -1;   // none  EXAMPLE WIRING
constexpr bool kMotor1Invert = false;  // EXAMPLE WIRING

// ---- both motors ------------------------------------------------------------------------
constexpr bool kEnActiveHigh = true;  // TB6612FNG STBY: high = on
/// Efforts at or below this are "off" (5 % duty: too little to turn a 30:1
/// gearmotor, it would only hum).
constexpr float kDeadband = 0.05f;

// ---- channel 0: encoder (on motor A's shaft) ----------------------------------------------
// Interrupt pins only: on the Mega 2, 3, 18, 19, 20, 21.
constexpr int kEncoder0PinA = 2;   // INT4, encoder A (yellow on many JGB37-520)  EXAMPLE WIRING
constexpr int kEncoder0PinB = 3;   // INT5, encoder B (green)  EXAMPLE WIRING

// ---- channel 1: encoder (on motor B's shaft) ----------------------------------------------
constexpr int kEncoder1PinA = 18;  // INT3 (also TX1: Serial1 stays unused)  EXAMPLE WIRING
constexpr int kEncoder1PinB = 19;  // INT2 (also RX1)  EXAMPLE WIRING

// ---- both encoders ----------------------------------------------------------------------
/// Counts per OUTPUT-shaft turn after x4: 11 pulses × 4 edges × 30:1 = 1320.
constexpr uint32_t kEncoderCpr = 11u * 4u * 30u;
constexpr bool kEncoderInvert = false;
/// The encoder board's outputs are open-collector on many modules: the
/// Mega's internal pull-ups (about 20-50 kΩ) are enough for short wires.
constexpr bool kEncoderPullups = true;
/// Faster than this (output rev/s) is an implausible jump → ENCODER fault. The
/// gearmotor's no-load speed is about 5.5 rev/s (330 rpm).
constexpr float kEncoderMaxRevPerS = 20.0f;
/// Velocity filter: at 1320 cpr one count per 2 ms tick is 2.4 rad/s.
constexpr float kEncoderVelocityTauS = 0.02f;

// ---- control (both channels) ------------------------------------------------------------
/// The following-error threshold at the output shaft (rad); above it the
/// channel disables and latches FOLLOWING_ERROR (SAFETY.md rule 6).
constexpr float kFollowingErrorRad = 0.5f;
/// Starting PID gains: the controller output is an effort (-1 .. 1), so kp is
/// effort per rad: full effort at 0.25 rad of error. The library's default
/// (kp 50) is for velocity-commanded steppers. Tune with the hardware
/// profile's `pid` (CONFIGURE_JOINT).
constexpr float kKp = 4.0f;
constexpr float kKi = 0.0f;
constexpr float kKd = 0.0f;

// ---- E-stop input -------------------------------------------------------------------------
// The E-stop's normally closed contact between this pin and GND, with the
// pull-up. Running = LOW. Pressed, or a wire broken or unplugged = HIGH =
// E-stop. The E-stop's main contact must also cut the motor supply
// (SAFETY.md §1). With nothing wired here the board reports ESTOP: on purpose.
constexpr int kEstopPin = 30;             // EXAMPLE WIRING
constexpr bool kEstopActiveHigh = true;   // NC contact to GND
constexpr bool kEstopPullup = true;       // internal; an external 4.7 kΩ to 5 V is better
constexpr uint32_t kEstopReleaseMs = 50;  // contact bounce on release

// ---- bus voltage (STATUS vbus) -------------------------------------------------------------
constexpr int kVbusPin = -1;         // not measured; e.g. A0 through a divider  EXAMPLE WIRING
constexpr float kVbusScale = 11.0f;  // (100 kΩ + 10 kΩ) / 10 kΩ: 12 V reads 1.09 V

// ---- the structures the port takes ------------------------------------------------------

inline robosim::arduino::PwmHBridgeConfig motor(int pwm, int in1, int in2, int en, bool invert) {
  robosim::arduino::PwmHBridgeConfig c;
  c.pwm_pin = pwm;
  c.in1_pin = in1;
  c.in2_pin = in2;
  c.en_pin = en;
  c.en_active_high = kEnActiveHigh;
  c.invert = invert;
  c.deadband = kDeadband;
  return c;
}

inline robosim::arduino::PwmHBridgeConfig motor0() {
  return motor(kMotor0PwmPin, kMotor0In1Pin, kMotor0In2Pin, kMotor0EnPin, kMotor0Invert);
}

inline robosim::arduino::PwmHBridgeConfig motor1() {
  return motor(kMotor1PwmPin, kMotor1In1Pin, kMotor1In2Pin, kMotor1EnPin, kMotor1Invert);
}

inline robosim::arduino::InterruptQuadratureConfig encoder(int a, int b) {
  robosim::arduino::InterruptQuadratureConfig c;
  c.pin_a = a;
  c.pin_b = b;
  c.cpr = kEncoderCpr;
  c.invert = kEncoderInvert;
  c.pullups = kEncoderPullups;
  c.max_rev_per_s = kEncoderMaxRevPerS;
  c.velocity_tau_s = kEncoderVelocityTauS;
  return c;
}

inline robosim::arduino::InterruptQuadratureConfig encoder0() {
  return encoder(kEncoder0PinA, kEncoder0PinB);
}

inline robosim::arduino::InterruptQuadratureConfig encoder1() {
  return encoder(kEncoder1PinA, kEncoder1PinB);
}

inline robosim::PidGains gains() {
  robosim::PidGains g;
  g.kp = kKp;
  g.ki = kKi;
  g.kd = kKd;
  return g;
}

inline robosim::arduino::ArduinoBoardConfig boardConfig() {
  robosim::arduino::ArduinoBoardConfig c;
  c.estop_pin = kEstopPin;
  c.estop_active_high = kEstopActiveHigh;
  c.estop_pullup = kEstopPullup;
  c.estop_release_ms = kEstopReleaseMs;
  c.uid = kUid;
  c.uid_eeprom_addr = kUidEepromAddr;
  c.vbus_pin = kVbusPin;
  c.vbus_scale = kVbusScale;
  c.control_hz = kControlHz;
  return c;
}

}  // namespace board
