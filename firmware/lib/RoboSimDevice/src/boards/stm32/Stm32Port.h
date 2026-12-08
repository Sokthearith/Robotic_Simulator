// The STM32 board port of RoboSimDevice, in one include (P4-T5), for
// stm32duino (the Arduino core for STM32):
//
//   Stm32Board                 IBoard: clock, uid, E-stop input, lock, 1 kHz control interrupt
//   StepDirMotor               IMotor: step/dir/enable, steps from a 32-bit timer's PWM channel
//   TimerEncoder               IEncoder: A/B on a timer in encoder mode
//   ClosedLoopStepperSettings  IDriverSettings: CONFIGURE_JOINT's motor/encoder objects
//   StreamTransport            ITransport over Serial (the ESP32 port's: it is
//                              plain Arduino, nothing ESP32 in it)
//
// Used by src/stm32_nucleo_f446re/main.cpp. Pins and parts live in the
// application's board_config.h, never here.
#pragma once

#include "../esp32/StreamTransport.h"
#include "ClosedLoopStepperSettings.h"
#include "StepDirMotor.h"
#include "Stm32Board.h"
#include "TimerEncoder.h"

namespace robosim {
namespace stm32 {

using StreamTransport = esp32::StreamTransport;

}  // namespace stm32
}  // namespace robosim
