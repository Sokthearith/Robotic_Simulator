// The ESP32 board port of RoboSimDevice, in one include (P3-T5):
//
//   Esp32Board                 IBoard: clock, uid, E-stop input, lock, 1 kHz control task
//   StepDirMotor               IMotor: step/dir/enable, steps from a hardware timer
//   QuadratureEncoder          IEncoder: A/B on the PCNT pulse counter
//   ClosedLoopStepperSettings  IDriverSettings: CONFIGURE_JOINT's motor/encoder objects
//   StreamTransport            ITransport over Serial
//
// Used by src/esp32_placeholder/main.cpp. Pins and parts live in the
// application's board_config.h, never here.
#pragma once

#include "ClosedLoopStepperSettings.h"
#include "Esp32Board.h"
#include "QuadratureEncoder.h"
#include "StepDirMotor.h"
#include "StreamTransport.h"
