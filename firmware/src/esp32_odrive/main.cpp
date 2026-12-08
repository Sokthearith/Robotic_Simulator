// RoboSimDevice on the owner's bench: a FireBeetle 2 ESP32-E driving one MKS
// ODrive Mini (node 2) over CAN (ADR-0014, docs/boards/esp32-can-odrive.md).
// Never flashed by an agent; the owner flashes it for HT-10…HT-15:
//
//   pio run -e esp32_odrive -d firmware -t upload            TWAI + a transceiver
//   pio run -e esp32_odrive_mcp2515 -d firmware -t upload    an MCP2515 SPI module
//
// One ODriveChannel (channel 0). The ODrive runs the motor's loops; the ESP32
// keeps protocol v0, the limits, the trajectory, the watchdog, faults and STOP
// (odrive/ODriveChannel.h).
//
// Threads (see boards/esp32/Esp32Board.h):
//   loop()        core 1, priority 1: device.poll(), as often as possible
//   control task  core 1, priority 10: device.controlTick(0.001f) at 1 kHz;
//                 the channel reads and writes the CAN bus there
//
// HELLO is answered within about 50 ms of boot once the ODrive is heard;
// setup() waits for the ODrive's first heartbeat, at most
// kFirstHeartbeatWaitMs (250 ms) when it is silent, and has no other delay.
#include <Arduino.h>
#include <RoboSimDevice.h>
#include <boards/esp32/Esp32Board.h>
#include <boards/esp32/StreamTransport.h>
#include <odrive/ODriveChannel.h>

#if defined(ROBOSIM_CAN_MCP2515)
#include <boards/esp32/can/Mcp2515CanBus.h>
#else
#include <boards/esp32/can/TwaiCanBus.h>
#endif

#include "board_config.h"

using namespace robosim;
using namespace robosim::esp32;

namespace {

#if defined(ROBOSIM_CAN_MCP2515)
Mcp2515CanBus::Config canConfig() {
  Mcp2515CanBus::Config c;
  c.cs_pin = board::kMcpCsPin;
  c.sck_pin = board::kMcpSckPin;
  c.miso_pin = board::kMcpMisoPin;
  c.mosi_pin = board::kMcpMosiPin;
  c.bitrate = board::kCanBitrate;
  c.crystal_hz = board::kMcpCrystalHz;
  return c;
}
Mcp2515CanBus can(canConfig());
#else
TwaiCanBus can(board::kTwaiTxPin, board::kTwaiRxPin, board::kCanBitrate);
#endif

ODriveChannel::Config driveConfig() {
  ODriveChannel::Config c;
  c.pos_gain = board::kPosGain;
  c.vel_gain = board::kVelGain;
  c.vel_integrator_gain = board::kVelIntegratorGain;
  c.gains_known = board::kGainsMatchDrive;
  c.current_limit = board::kCurrentLimitA;
  c.following_error_limit = board::kFollowingErrorRad;
  return c;
}

// Static storage: no heap after setup() (the device alone is about 38 KB).
ODriveChannel channel0(can, board::kNodeId, driveConfig());
Esp32Board esp32board(board::boardConfig());
StreamTransport transport(Serial);
RoboSimDevice device(board::kDeviceName, board::kBoardName, board::kFwVersion);

void controlTick(void* /*arg*/, float dt) { device.controlTick(dt); }

/// The longest setup() waits for the ODrive's first heartbeat (two of its
/// 100 ms periods and a margin).
constexpr uint32_t kFirstHeartbeatWaitMs = 250;

}  // namespace

void setup() {
  // 1. The lock, the E-stop input, the uid. (The ODrive powers up in IDLE;
  //    the channel's begin() sends IDLE again in case an earlier run left
  //    the axis in closed loop: SAFETY.md rule 1.)
  esp32board.begin();

  // 2. The host link. Buffer sizes must be set before begin().
  Serial.setRxBufferSize(board::kRxBufferBytes);
  Serial.setTxBufferSize(board::kTxBufferBytes);
  Serial.begin(board::kBaud);

  // 3. The CAN bus, then the device: begin() starts the channel (IDLE to the
  //    axis), then the control task. From here on HELLO is answered. A bus
  //    that didn't start (no transceiver, MCP2515 not answering) leaves the
  //    channel unable to enable; STATUS then shows DRIVER.
  if (!can.begin()) {
    Serial.println("# can: the controller didn't start (wiring, crystal or bit rate)");
  }
  device.addChannel(channel0, channel0.channelInfo());
  device.begin(transport, esp32board);
  esp32board.startControlTask(&controlTick, nullptr);

  // 4. Give the ODrive time to be heard (it sends a heartbeat every 100 ms)
  //    before the first host message is read: ENABLE needs one (SAFETY.md
  //    rule 1), and a host that connects as the board resets sends it at once.
  //    An ODrive that stays silent is reported when ENABLE is refused.
  const uint32_t start = millis();
  for (;;) {
    esp32board.lock();  // the control task updates the channel
    const bool heard = channel0.online();
    esp32board.unlock();
    if (heard || millis() - start >= kFirstHeartbeatWaitMs) break;
    delay(5);
  }
}

void loop() { device.poll(); }
