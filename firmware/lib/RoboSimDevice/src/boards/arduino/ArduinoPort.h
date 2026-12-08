// The Arduino board port of RoboSimDevice, in one include (P4-T7). Plain
// Arduino API, so it builds on any Arduino-compatible board; on AVR the
// control tick runs from Timer1 (ArduinoBoard.h).
//
//   ArduinoBoard                IBoard: clock, uid, E-stop input, lock, control tick
//   PwmHBridgeMotor             IMotor: a brushed DC motor through an H-bridge
//   InterruptQuadratureEncoder  IEncoder: A/B on two external-interrupt pins
//   DcQuadratureSettings        IDriverSettings + ChannelInfo: motor "dc", encoder "quadrature"
//   StreamTransport             ITransport over Serial (the ESP32 port's: it is plain Arduino)
//
// Used by src/arduino_mega2560/main.cpp. Pins and parts live in the
// application's board_config.h, never here.
#pragma once

#include "../esp32/StreamTransport.h"
#include "ArduinoBoard.h"
#include "DcQuadratureSettings.h"
#include "InterruptQuadratureEncoder.h"
#include "PwmHBridgeMotor.h"

namespace robosim {
namespace arduino {

/// ITransport over any Arduino Stream. boards/esp32/StreamTransport.h uses
/// nothing but the Arduino core, so this port shares it.
using StreamTransport = esp32::StreamTransport;

}  // namespace arduino
}  // namespace robosim
