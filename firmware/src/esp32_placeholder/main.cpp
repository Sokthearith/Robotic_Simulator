// RoboSimDevice on a generic ESP32 dev board with PLACEHOLDER pins
// (board_config.h): one closed-loop stepper channel. Never flashed by an
// agent; the owner flashes it for the bench tests (docs/HARDWARE_TESTS.md):
//
//   pio run -e esp32_placeholder -d firmware -t upload
//
// Threads (see boards/esp32/Esp32Board.h):
//   loop()        core 1, priority 1: device.poll(), as often as possible
//   control task  core 1, priority 10: device.controlTick(0.001f) at 1 kHz
//
// HELLO within 50 ms of boot: many ESP32 boards reset when the host opens the
// port (DTR/RTS, HARDWARE_ABSTRACTION.md §3). setup() has no delay() and no
// blocking call: it sets the pins safe, opens Serial and starts the device in
// well under 10 ms, then loop() polls. A HELLO that arrives while the ROM
// bootloader runs is lost; the host's retry gets the answer.
#include <Arduino.h>
#include <RoboSimDevice.h>

#include "board_config.h"

using namespace robosim;
using namespace robosim::esp32;

namespace {

// Static storage: the device alone is about 38 KB (device/Device.h).
StepDirMotor motor0(board::motor0());
QuadratureEncoder encoder0(board::encoder0());
PidChannel channel0(motor0, encoder0);
ClosedLoopStepperSettings settings0(motor0, encoder0);

Esp32Board esp32board(board::boardConfig());
StreamTransport transport(Serial);
RoboSimDevice device(board::kDeviceName, board::kBoardName, board::kFwVersion);

void controlTick(void* /*arg*/, float dt) { device.controlTick(dt); }

}  // namespace

void setup() {
  // 1. The driver off and STEP low before anything else (SAFETY.md rule 1).
  //    If this fails the motor never powers up; a move then latches
  //    FOLLOWING_ERROR.
  motor0.begin();

  // 2. The lock, the E-stop input, the uid.
  esp32board.begin();

  // 3. The host link. Buffer sizes must be set before begin().
  Serial.setRxBufferSize(board::kRxBufferBytes);
  Serial.setTxBufferSize(board::kTxBufferBytes);
  Serial.begin(board::kBaud);

  // 4. The device: the channel (encoder started, motor disabled), then the
  //    control task. From here on HELLO is answered.
  channel0.setFollowingErrorLimit(board::kFollowingErrorRad);
  device.addChannel(channel0, settings0.channelInfo());
  device.begin(transport, esp32board);
  esp32board.startControlTask(&controlTick, nullptr);
}

void loop() { device.poll(); }
