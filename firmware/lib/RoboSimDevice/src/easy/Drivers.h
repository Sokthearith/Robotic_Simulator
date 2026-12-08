// The simple API's driver descriptions (ADR-0015, docs/ARDUINO_API.md): what a
// sketch writes to say which motor driver and encoder a joint has.
//
//     StepDir(26, 27, 25)                     STEP, DIR, EN pins (a stepper driver)
//     PwmHBridge(18, 19)                      PWM, DIR pins (a DC motor driver)
//     Quadrature(32, 33, 4000)                A, B pins, counts per turn (after x4)
//     CanBus::twai(5, 4, 250000)              the ESP32's own CAN + a transceiver
//     CanBus::mcp2515(5, 250000, 8000000)     an MCP2515 SPI module: CS, bit/s, crystal
//     ODrive(can, 2)                          an ODrive axis on that bus, CAN node 2
//
// They are plain values: no pins are touched until robot.addJoint() builds the
// joint from them. Optional settings chain on, e.g.
// `StepDir(26, 27, 25).microsteps(8).reversed()`.
//
// What is NOT here on purpose: the gear ratio, the joint limits and the
// direction of the joint. They live in the robot file and the hardware profile
// on the computer, and reach the board in CONFIGURE_JOINT (SAFETY.md rule 2),
// so there is one place for them.
//
// Pure C++, no Arduino headers.
#pragma once

#include <stdint.h>

namespace robosim {
namespace easy {

/// A step/dir stepper driver (A4988, DRV8825, TMC2209 in step/dir mode...).
/// `enable` is the driver's EN pin, or -1 when it has none.
/// steps_per_rev and microsteps are defaults: the hardware profile's
/// CONFIGURE_JOINT replaces them.
struct StepDir {
  int step_pin;
  int dir_pin;
  int enable_pin;
  bool enable_active_high = false;  ///< EN low = driver on (A4988, DRV8825, TMC2209)
  bool invert = false;
  uint32_t steps_per_rev_ = 200;    ///< a 1.8° motor
  uint32_t microsteps_ = 16;
  uint32_t max_step_rate_ = 20000;  ///< steps/s
  uint32_t dir_setup_us_ = 5;       ///< DIR-to-STEP setup time (µs)

  constexpr StepDir(int step, int dir, int enable = -1)
      : step_pin(step), dir_pin(dir), enable_pin(enable) {}

  /// Full steps per motor turn (200 for a 1.8° motor).
  constexpr StepDir stepsPerRev(uint32_t n) const { return with(&StepDir::steps_per_rev_, n); }
  /// Microsteps per full step, as set on the driver.
  constexpr StepDir microsteps(uint32_t n) const { return with(&StepDir::microsteps_, n); }
  /// The fastest step rate the driver and motor take (steps/s).
  constexpr StepDir maxStepRate(uint32_t n) const { return with(&StepDir::max_step_rate_, n); }
  /// The motor turns the other way.
  constexpr StepDir reversed() const {
    StepDir d = *this;
    d.invert = !d.invert;
    return d;
  }
  /// The EN pin is high to turn the driver on (most are low).
  constexpr StepDir enableActiveHigh() const {
    StepDir d = *this;
    d.enable_active_high = true;
    return d;
  }

 private:
  constexpr StepDir with(uint32_t StepDir::*field, uint32_t n) const {
    StepDir d = *this;
    d.*field = n;
    return d;
  }
};

/// A brushed DC motor through an H-bridge. Two wirings:
/// - PWM + DIR (Cytron MD10C, DRV8838): `PwmHBridge(pwm, dir)`;
/// - PWM + IN1 + IN2 (L298N, TB6612FNG): `PwmHBridge(pwm, in1).in2(pin)`.
/// A DC motor needs an encoder: addJoint(name, PwmHBridge(...), Quadrature(...)).
struct PwmHBridge {
  int pwm_pin;
  int dir_pin;  ///< DIR, or IN1 when in2_pin is set
  int in2_pin = -1;
  int enable_pin = -1;
  bool enable_active_high = true;
  bool invert = false;
  float deadband_ = 0.0f;

  constexpr PwmHBridge(int pwm, int dir) : pwm_pin(pwm), dir_pin(dir) {}

  /// The bridge's second input (IN2); the DIR pin is then IN1.
  constexpr PwmHBridge in2(int pin) const {
    PwmHBridge d = *this;
    d.in2_pin = pin;
    return d;
  }
  /// An enable / standby pin (TB6612FNG STBY), on when `active_high`.
  constexpr PwmHBridge enablePin(int pin, bool active_high = true) const {
    PwmHBridge d = *this;
    d.enable_pin = pin;
    d.enable_active_high = active_high;
    return d;
  }
  /// The motor turns the other way.
  constexpr PwmHBridge reversed() const {
    PwmHBridge d = *this;
    d.invert = !d.invert;
    return d;
  }
  /// Efforts at or below this (0 .. 0.5) switch the motor off: no humming.
  constexpr PwmHBridge deadband(float effort) const {
    PwmHBridge d = *this;
    d.deadband_ = effort;
    return d;
  }
};

/// An A/B incremental encoder. `cpr` is counts per motor turn after x4
/// decoding (a 1000-line encoder: 4000). The hardware profile's
/// CONFIGURE_JOINT may replace it.
struct Quadrature {
  int a_pin;
  int b_pin;
  uint32_t cpr;
  bool invert = false;
  bool pullups_ = true;  ///< the ESP32's internal pull-ups (open-collector outputs)

  constexpr Quadrature(int a, int b, uint32_t counts_per_rev)
      : a_pin(a), b_pin(b), cpr(counts_per_rev) {}

  /// Count the other way (A and B swapped).
  constexpr Quadrature reversed() const {
    Quadrature d = *this;
    d.invert = !d.invert;
    return d;
  }
  /// No internal pull-ups (the encoder drives its outputs high itself).
  constexpr Quadrature noPullups() const {
    Quadrature d = *this;
    d.pullups_ = false;
    return d;
  }
};

/// A CAN bus. One per board is the usual case; ODrive(can, node) puts axes on it.
struct CanBus {
  enum class Kind : uint8_t {
    Twai,     ///< the ESP32's own CAN controller + a transceiver (TJA1050, MCP2562, SN65HVD230)
    Mcp2515,  ///< an MCP2515 SPI module (needs the autowp-mcp2515 library)
  };
  Kind kind;
  int pin1;  ///< TWAI: TX pin; MCP2515: CS pin
  int pin2;  ///< TWAI: RX pin; MCP2515: unused (-1)
  uint32_t bitrate;
  uint32_t crystal_hz;  ///< MCP2515 only: the crystal on the module (8 MHz: 8000000)

  /// The ESP32's own CAN (TWAI): TX and RX pins to the transceiver, bit/s.
  /// The ODrive's default is 250000.
  static constexpr CanBus twai(int tx_pin, int rx_pin, uint32_t bitrate = 250000) {
    return CanBus{Kind::Twai, tx_pin, rx_pin, bitrate, 0};
  }
  /// An MCP2515 module on the board's SPI pins: its CS pin, bit/s, and the
  /// crystal printed on the module (8.000 = 8 MHz). A wrong crystal value
  /// gives a wrong bit rate, and nothing is received.
  static constexpr CanBus mcp2515(int cs_pin, uint32_t bitrate = 250000,
                                  uint32_t crystal_hz = 8000000) {
    return CanBus{Kind::Mcp2515, cs_pin, -1, bitrate, crystal_hz};
  }

  /// The same bus (several ODrives on one bus share it).
  constexpr bool operator==(const CanBus& o) const {
    return kind == o.kind && pin1 == o.pin1 && pin2 == o.pin2 && bitrate == o.bitrate &&
           crystal_hz == o.crystal_hz;
  }
  constexpr bool operator!=(const CanBus& o) const { return !(*this == o); }
};

/// One ODrive axis (ODrive firmware 0.5.x, CANSimple; an MKS ODrive Mini) on
/// a CAN bus, with its CAN node id (odrv0.axis0.config.can_node_id).
/// The ODrive runs the motor's loop; the board keeps the limits, the
/// watchdog, the faults and STOP (ADR-0014).
///
/// currentLimit(amps) is required before the app can Enable it: at every
/// ENABLE the board sets the ODrive's current limit to it (Set_Limits), over
/// the drive's own motor.config.current_lim. Give odrivetool's value or lower.
/// Without it the joint is there, but ENABLE is refused and says why.
struct ODrive {
  CanBus bus;
  uint8_t node_id;
  float current_limit = 0.0f;  ///< A; 0: not set (ENABLE is refused)
  bool current_limit_set = false;

  constexpr ODrive(const CanBus& can, uint8_t node) : bus(can), node_id(node) {}

  /// The ODrive's current limit while enabled (A): odrivetool's
  /// motor.config.current_lim, or lower.
  constexpr ODrive currentLimit(float amps) const {
    ODrive d = *this;
    d.current_limit = amps;
    d.current_limit_set = true;
    return d;
  }
};

}  // namespace easy
}  // namespace robosim
