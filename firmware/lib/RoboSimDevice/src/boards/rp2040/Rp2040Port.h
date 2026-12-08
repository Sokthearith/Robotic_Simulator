// The RP2040 board port of RoboSimDevice, in one include (P4-T6):
//
//   Rp2040Board                IBoard: clock, uid, E-stop input, lock, 1 kHz loop on core 1
//   PioStepMotor               IMotor: step/dir/enable, steps from a PIO state machine
//   PioQuadratureEncoder       IEncoder: A/B decoded by a PIO state machine
//   ClosedLoopStepperSettings  IDriverSettings: CONFIGURE_JOINT's motor/encoder objects
//   StreamTransport            ITransport over Serial (USB CDC); the ESP32 port's
//                              adapter, which needs only Arduino's Stream
//
// PIO use for one channel: 2 state machines of the 8, and 49 of the 64
// instruction words: step_generator (25) on one PIO block, quadrature_encoder
// (24, loaded at address 0) on the other. More channels share the two
// programs: up to 4 channels (4 state machines per block).
//
// Used by src/rp2040_pico/main.cpp. Pins and parts live in the application's
// board_config.h, never here.
#pragma once

#include "../esp32/StreamTransport.h"
#include "ClosedLoopStepperSettings.h"
#include "PioQuadratureEncoder.h"
#include "PioStepMotor.h"
#include "Rp2040Board.h"

namespace robosim {
namespace rp2040 {

/// The ESP32 port's Stream adapter: it has no ESP32 code, only Arduino's Stream.
using StreamTransport = esp32::StreamTransport;

}  // namespace rp2040
}  // namespace robosim
