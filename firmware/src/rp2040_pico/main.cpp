// RoboSimDevice on a Raspberry Pi Pico (RP2040) with EXAMPLE WIRING
// (board_config.h, docs/boards/rp2040-pico.md): one closed-loop stepper
// channel. Never flashed by an agent; the owner flashes it for the bench tests
// (docs/HARDWARE_TESTS.md):
//
//   pio run -e rp2040_pico -d firmware -t upload
//
// Threads (see boards/rp2040/Rp2040Board.h):
//   core 0  loop():  device.poll(), as often as possible; USB interrupts
//   core 1  loop1(): picoboard.runControlCore(): device.controlTick(0.001f) at 1 kHz
//   PIO     step pulses and encoder counts, in hardware
//
// HELLO: the Pico talks over its own USB port (USB CDC). Unlike many ESP32
// boards, opening the port (DTR/RTS) does NOT reset it: the board boots when
// it is powered or plugged in, and is normally long past setup() when the
// host opens the port, so HELLO is answered at once. (HARDWARE_ABSTRACTION
// §3's "HELLO within 50 ms of boot" is about boards that reset on open.) After
// a power-up the Pico needs USB enumeration (about 1 s) before the port even
// exists; setup() itself has no delay() and no wait for the host (no
// `while (!Serial)`), and the device answers HELLO from its end.
// Two consequences: the device keeps its state while the port is closed
// (latched faults stay; an enabled channel is stopped by the watchdog when
// the heartbeats stop, SAFETY.md rule 3), and opening the port at 1200 baud
// reboots the Pico into its USB bootloader (that is how uploads start).
#include <Arduino.h>
#include <RoboSimDevice.h>

#include "board_config.h"

using namespace robosim;
using namespace robosim::rp2040;

namespace {

// Static storage: the device alone is about 38 KB (device/Device.h).
PioStepMotor motor0(board::motor0());
PioQuadratureEncoder encoder0(board::encoder0());
PidChannel channel0(motor0, encoder0);
ClosedLoopStepperSettings settings0(motor0, encoder0);

Rp2040Board picoboard(board::boardConfig());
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
  picoboard.begin();

  // 3. The host link: USB CDC, already started by the core before setup().
  Serial.begin(board::kBaud);

  // 4. The device: the channel (encoder started, motor disabled), then the
  //    control loop on core 1. From here on HELLO is answered.
  channel0.setFollowingErrorLimit(board::kFollowingErrorRad);
  device.addChannel(channel0, settings0.channelInfo());
  device.begin(transport, picoboard);
  picoboard.startControlTask(&controlTick, nullptr);
}

void loop() { device.poll(); }

// Core 1. Defining loop1() makes arduino-pico start core 1 (before setup());
// runControlCore() waits for startControlTask() and never returns.
void loop1() { picoboard.runControlCore(); }
