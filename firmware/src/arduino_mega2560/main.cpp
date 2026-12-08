// RoboSimDevice on an Arduino Mega 2560 with EXAMPLE WIRING (board_config.h):
// two channels, each a DC gearmotor on an L298N and a quadrature encoder on
// two interrupt pins. Never flashed by an agent; the owner uploads it for the
// bench tests (docs/boards/arduino-mega2560.md, docs/HARDWARE_TESTS.md):
//
//   pio run -e arduino_mega2560 -d firmware -t upload
//
// Reduced settings for 8 KB of RAM (platformio.ini, config.h): a receive
// queue of 4 messages, 2 channels; telemetry at most 100 Hz.
//
// Two contexts, one core (see boards/arduino/ArduinoBoard.h):
//   loop()            device.poll(), as often as possible
//   Timer1 interrupt  device.controlTick(1 / kControlHz), with interrupts on,
//                     so the encoder and UART interrupts run during it
// The board lock masks the Timer1 interrupt while poll() touches a channel.
//
// HELLO after a reset: opening the USB port resets the Mega (DTR), like an
// Uno. The bootloader then waits about 1 s for an upload before it starts
// this sketch, and any byte that arrives in that second keeps it in the
// bootloader for several seconds more. setup() itself takes a few ms; HELLO
// is answered from the end of setup(), on the first loop() pass. So the host
// must wait about 1.5 s after opening the port before its first HELLO
// (HARDWARE_ABSTRACTION.md §3; docs/boards/arduino-mega2560.md).
#include <Arduino.h>
#include <RoboSimDevice.h>

#include "board_config.h"

using namespace robosim;
using namespace robosim::arduino;

namespace {

// Static storage: the device is about 4.5 KB with these settings (Device.h).
PwmHBridgeMotor motor0(board::motor0());
InterruptQuadratureEncoder encoder0(board::encoder0());
PidChannel channel0(motor0, encoder0);
DcQuadratureSettings settings0(motor0, encoder0);

PwmHBridgeMotor motor1(board::motor1());
InterruptQuadratureEncoder encoder1(board::encoder1());
PidChannel channel1(motor1, encoder1);
DcQuadratureSettings settings1(motor1, encoder1);

ArduinoBoard mega(board::boardConfig());
StreamTransport transport(Serial);
RoboSimDevice device(board::kDeviceName, board::kBoardName, board::kFwVersion);

void controlTick(void* /*arg*/, float dt) { device.controlTick(dt); }

void setUpChannel(PidChannel& channel) {
  channel.setFollowingErrorLimit(board::kFollowingErrorRad);
  // The starting gains for an effort-commanded DC motor; the default limits
  // and stop mode stay (CONFIGURE_JOINT sets the real ones).
  channel.configure(Limits{}, board::gains(), StopMode::Decel);
}

}  // namespace

void setup() {
  // 1. Both bridges off before anything else (SAFETY.md rule 1). If one
  //    fails (a wrong pin), its motor never powers up; a move then latches
  //    FOLLOWING_ERROR.
  motor0.begin();
  motor1.begin();

  // 2. The E-stop input and the uid.
  mega.begin();

  // 3. The host link.
  Serial.begin(board::kBaud);

  // 4. The device: the channels (encoders started, motors disabled), then the
  //    control tick. From the first loop() pass on, HELLO is answered.
  setUpChannel(channel0);
  setUpChannel(channel1);
  device.setMaxTelemetryHz(board::kMaxTelemetryHz);
  device.addChannel(channel0, settings0.channelInfo(mega.controlHz()));
  device.addChannel(channel1, settings1.channelInfo(mega.controlHz()));
  device.begin(transport, mega);
  mega.startControl(&controlTick, nullptr);
}

void loop() {
  device.poll();
  mega.pollControl();  // the tick, on a board without Timer1 (a no-op on the Mega)
}
