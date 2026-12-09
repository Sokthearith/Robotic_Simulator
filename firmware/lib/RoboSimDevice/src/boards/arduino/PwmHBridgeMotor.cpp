// The native builds compile every library source: this file is empty there.
#if defined(ARDUINO)

#include "PwmHBridgeMotor.h"

#include <Arduino.h>

#include "../../compat.h"
#include "ArduinoBoard.h"  // ROBOSIM_ARDUINO_TIMER1

namespace robosim {
namespace arduino {

namespace {

/// Set the level first, so the pin never shows the other one when it
/// becomes an output (on AVR the level is latched while the pin is an input).
void outputAt(int pin, bool high) {
  digitalWrite(pin, high ? HIGH : LOW);
  pinMode(pin, OUTPUT);
  digitalWrite(pin, high ? HIGH : LOW);
}

bool pwmPinUsable(int pin) {
#if defined(digitalPinHasPWM)
  if (!digitalPinHasPWM(pin)) {
    return false;
  }
#endif
#if ROBOSIM_ARDUINO_TIMER1 && defined(TIMER1A)
  // ArduinoBoard's control tick owns Timer1: analogWrite() there would change its period.
  const uint8_t timer = digitalPinToTimer(pin);
  if (timer == TIMER1A || timer == TIMER1B
#if defined(TIMER1C)
      || timer == TIMER1C
#endif
  ) {
    return false;
  }
#endif
  (void)pin;
  return true;
}

/// The ESP32's PWM frequency for `pin` (analogWrite attaches LEDC at duty 0
/// first: the frequency is a per-pin setting there).
void setFrequency(int pin, const PwmHBridgeConfig& c) {
#if defined(ESP_PLATFORM)
  analogWrite(pin, 0);
  if (c.pwm_hz != 0) {
    analogWriteFrequency(pin, c.pwm_hz);
  }
#else
  (void)pin;
  (void)c;
#endif
}

}  // namespace

bool PwmHBridgeMotor::begin() {
  if (ready_) {
    return true;
  }
  enabled_ = false;
  // The enable pin first: the bridge stays off (SAFETY.md rule 1).
  if (config_.en_pin >= 0) {
    outputAt(config_.en_pin, !config_.en_active_high);
  }
  if (config_.in1_pin < 0 || (config_.pwm_pin < 0 && !inIn())) {
    return false;
  }
  if (config_.pwm_pin >= 0) {
    outputAt(config_.pwm_pin, false);
  }
  outputAt(config_.in1_pin, false);
  if (config_.in2_pin >= 0) {
    outputAt(config_.in2_pin, false);
  }
  duty_ = 0;
  dir_ = 0;
  const bool pins_ok = inIn() ? pwmPinUsable(config_.in1_pin) && pwmPinUsable(config_.in2_pin)
                              : pwmPinUsable(config_.pwm_pin);
  if (!pins_ok || config_.pwm_max == 0 ||
      !(config_.deadband >= 0.0f && config_.deadband <= 0.5f)) {
    return false;
  }
  if (inIn()) {
    setFrequency(config_.in1_pin, config_);
    setFrequency(config_.in2_pin, config_);
  } else {
    setFrequency(config_.pwm_pin, config_);
  }
  ready_ = true;
  return true;
}

void PwmHBridgeMotor::writeEnable(bool on) {
  if (config_.en_pin >= 0) {
    digitalWrite(config_.en_pin, on == config_.en_active_high ? HIGH : LOW);
  }
}

void PwmHBridgeMotor::writeBridge(int8_t dir, uint16_t duty) {
  if (inIn()) {
    if (dir != dir_) {
      // Both inputs to duty 0 first: never both high, never the old direction.
      analogWrite(config_.in1_pin, 0);
      analogWrite(config_.in2_pin, 0);
      duty_ = 0;
      dir_ = dir;
    }
    if (duty != duty_ && dir_ != 0) {
      analogWrite(dir_ > 0 ? config_.in1_pin : config_.in2_pin, duty);
      duty_ = duty;
    }
    return;
  }
  if (dir != dir_) {
    // Through duty 0: the bridge never drives the old direction with the new inputs.
    if (duty_ != 0) {
      analogWrite(config_.pwm_pin, 0);
      duty_ = 0;
    }
    if (config_.in2_pin >= 0) {
      digitalWrite(config_.in1_pin, dir > 0 ? HIGH : LOW);
      digitalWrite(config_.in2_pin, dir < 0 ? HIGH : LOW);
    } else if (dir != 0) {
      digitalWrite(config_.in1_pin, dir > 0 ? HIGH : LOW);  // DIR
    }
    dir_ = dir;
  }
  if (duty != duty_) {
    analogWrite(config_.pwm_pin, duty);
    duty_ = duty;
  }
}

void PwmHBridgeMotor::enable() {
  if (!ready_) {
    return;  // begin() failed: never power a bridge we can't drive
  }
  writeBridge(0, 0);
  writeEnable(true);
  enabled_ = true;
}

void PwmHBridgeMotor::disable() {
  // Order matters: no new output, then duty 0 and coast, then the enable off.
  enabled_ = false;
  if (!ready_) {
    writeEnable(false);
    return;
  }
  writeBridge(0, 0);
  writeEnable(false);
}

void PwmHBridgeMotor::setOutput(float u) {
  if (!enabled_) {
    return;
  }
  if (!isfinite(u)) {
    u = 0.0f;
  }
  u = u > 1.0f ? 1.0f : (u < -1.0f ? -1.0f : u);
  const float magnitude = fabs(u);
  if (magnitude <= config_.deadband) {
    writeBridge(0, 0);  // off: coast
    return;
  }
  long duty = lround(magnitude * static_cast<float>(config_.pwm_max));
  if (duty < 1) {
    duty = 1;
  } else if (duty > config_.pwm_max) {
    duty = config_.pwm_max;
  }
  const bool forward = (u > 0.0f) != config_.invert;
  writeBridge(forward ? 1 : -1, static_cast<uint16_t>(duty));
}

MotorCapabilities PwmHBridgeMotor::capabilities() const {
  MotorCapabilities caps;
  caps.max_output = 1.0f;          // a duty, -1 .. 1
  caps.velocity_output = false;    // an effort (voltage), not a speed
  caps.current_sense = false;
  return caps;
}

}  // namespace arduino
}  // namespace robosim

#endif  // ARDUINO
