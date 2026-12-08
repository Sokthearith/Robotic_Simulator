// RoboSimDevice on an STM32 Nucleo-F446RE with EXAMPLE WIRING
// (board_config.h): one closed-loop stepper channel. Never flashed by an
// agent; the owner flashes it for the bench tests (docs/HARDWARE_TESTS.md,
// docs/boards/stm32-nucleo-f446re.md):
//
//   pio run -e stm32_nucleo_f446re -d firmware -t upload
//
// Two contexts, one core, no RTOS (see boards/stm32/Stm32Board.h):
//   loop()          thread mode: device.poll(), as often as possible
//   TIM7 interrupt  device.controlTick(0.001f) at 1 kHz; the board lock masks it
// The step pulses (TIM2) and the encoder (TIM3) run in timer hardware.
//
// HELLO is answered from the end of setup(): it sets the pins safe, opens
// Serial and starts the device without a delay() or a blocking call. The
// Nucleo doesn't reset when the host opens the ST-LINK's COM port.
#include <Arduino.h>
#include <RoboSimDevice.h>

#include "board_config.h"

using namespace robosim;
using namespace robosim::stm32;

namespace {

// Static storage: the device alone is about 38 KB (device/Device.h).
StepDirMotor motor0(board::motor0());
TimerEncoder encoder0(board::encoder0());
PidChannel channel0(motor0, encoder0);
ClosedLoopStepperSettings settings0(motor0, encoder0);

Stm32Board stm32board(board::boardConfig());
StreamTransport transport(Serial);
RoboSimDevice device(board::kDeviceName, board::kBoardName, board::kFwVersion);

void controlTick(void* /*arg*/, float dt) { device.controlTick(dt); }

}  // namespace

void setup() {
  // 1. The driver off and STEP low before anything else (SAFETY.md rule 1).
  //    If this fails the motor never powers up; a move then latches
  //    FOLLOWING_ERROR.
  motor0.begin();

  // 2. The E-stop input, the uid, the cycle counter.
  stm32board.begin();

  // 3. The host link: USART2, the ST-LINK virtual COM port.
  Serial.begin(board::kBaud);
  // A debug line (the host logs lines starting with '#', DEVICE_PROTOCOL.md
  // §2). It is also what links the program: with Serial used only through
  // available()/read()/write(), stm32duino fails to link with "undefined
  // reference to `_write`" (newlib's stdio needs it, and the core defines it
  // next to Print), so keep one Serial.print here.
  Serial.print("# robosim-stm32 nucleo-f446re booting\n");

  // 4. The device: the channel (encoder started, motor disabled), then the
  //    control interrupt. From here on HELLO is answered.
  channel0.setFollowingErrorLimit(board::kFollowingErrorRad);
  device.addChannel(channel0, settings0.channelInfo());
  device.begin(transport, stm32board);
  stm32board.startControlTask(&controlTick, nullptr);
}

void loop() { device.poll(); }
