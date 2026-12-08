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
//
// Wi-Fi (env esp32_placeholder_wifi, which sets ROBOSIM_WIFI=1; P4-T4,
// ADR-0010): the same app, but the protocol goes over TCP port 5757
// (board::kTcpPort) instead of the UART, one client at a time
// (transport/TcpServerTransport.h). The UART then carries only "#" debug
// lines: whether Wi-Fi is up, the address to connect to, clients coming and
// going. It doesn't serve the protocol too: two hosts at once could fight
// over the same motors, and "one client at a time" would mean nothing.
// The network name and password come from wifi_secrets.h (git-ignored; copy
// wifi_secrets.example.h). Without it the build uses the example and the
// board says "# wifi: no credentials" instead of connecting.
//
//   pio run -e esp32_placeholder_wifi -d firmware -t upload
#include <Arduino.h>
#include <RoboSimDevice.h>

#include "board_config.h"

#ifndef ROBOSIM_WIFI
#define ROBOSIM_WIFI 0
#endif

#if ROBOSIM_WIFI
#include <WiFi.h>
#include <lwip/sockets.h>
#include <string.h>
#include <transport/TcpServerTransport.h>

#if __has_include("wifi_secrets.h")
#include "wifi_secrets.h"
#else
#include "wifi_secrets.example.h"  // placeholders: "# wifi: no credentials" at run time
#endif
#endif

using namespace robosim;
using namespace robosim::esp32;

namespace {

// Static storage: the device alone is about 38 KB (device/Device.h).
StepDirMotor motor0(board::motor0());
QuadratureEncoder encoder0(board::encoder0());
PidChannel channel0(motor0, encoder0);
ClosedLoopStepperSettings settings0(motor0, encoder0);

Esp32Board esp32board(board::boardConfig());
#if ROBOSIM_WIFI
WiFiServer server(board::kTcpPort);
TcpServerTransport<WiFiServer, WiFiClient> transport(server, &millis);
#else
StreamTransport transport(Serial);
#endif
RoboSimDevice device(board::kDeviceName, board::kBoardName, board::kFwVersion);

void controlTick(void* /*arg*/, float dt) { device.controlTick(dt); }

#if ROBOSIM_WIFI
constexpr unsigned long kWifiCheckMs = 250;  // how often loop() looks at the Wi-Fi state
bool wifi_up = false;
bool server_started = false;
unsigned long wifi_checked_ms = 0;

/// True unless wifi_secrets.h is missing or still holds the example's placeholders.
bool hasCredentials() {
  return strlen(ROBOSIM_WIFI_SSID) > 0 && strcmp(ROBOSIM_WIFI_SSID, "your-ssid") != 0;
}

/// A served client: replies go out at once, and a host that vanished without
/// closing (laptop asleep, out of range) is noticed in about 5 s, so its slot
/// is freed for the next one. The motors don't wait for that: the watchdog
/// stops them after watchdog_ms of silence, as over serial.
void onAccept(WiFiClient& client) {
  client.setNoDelay(true);
  const int on = 1;
  const int idle_s = 2;
  const int interval_s = 1;
  const int probes = 3;
  client.setSocketOption(SOL_SOCKET, SO_KEEPALIVE, &on, sizeof(on));
  client.setSocketOption(IPPROTO_TCP, TCP_KEEPIDLE, &idle_s, sizeof(idle_s));
  client.setSocketOption(IPPROTO_TCP, TCP_KEEPINTVL, &interval_s, sizeof(interval_s));
  client.setSocketOption(IPPROTO_TCP, TCP_KEEPCNT, &probes, sizeof(probes));
  const IPAddress ip = client.remoteIP();
  Serial.printf("# tcp: client %u.%u.%u.%u connected\n", ip[0], ip[1], ip[2], ip[3]);
}

/// After "# busy": close our sending side, so the client reads the line and then
/// the end of the stream, not a reset (TcpCommon.h).
void halfClose(WiFiClient& client) {
  if (client.fd() >= 0) shutdown(client.fd(), SHUT_WR);
}

/// Start the server once Wi-Fi is up, and say on the UART when it comes and goes.
/// Never blocks: the Wi-Fi driver reconnects by itself (setAutoReconnect).
void watchWifi() {
  const unsigned long now = millis();
  if (now - wifi_checked_ms < kWifiCheckMs) return;
  wifi_checked_ms = now;
  const bool up = WiFi.status() == WL_CONNECTED;
  if (up == wifi_up) return;
  wifi_up = up;
  if (!up) {
    Serial.println("# wifi: disconnected, reconnecting");
    return;
  }
  if (!server_started) {
    server.setNoDelay(true);
    server.begin();
    server_started = true;
  }
  const IPAddress ip = WiFi.localIP();
  Serial.printf("# wifi: connected; protocol v0 on %u.%u.%u.%u:%u (one client at a time)\n",
                ip[0], ip[1], ip[2], ip[3], static_cast<unsigned>(board::kTcpPort));
}

/// Join the network in the background; loop() starts the server when it's up.
void startWifi() {
  transport.setOnAccept(&onAccept);
  transport.setHalfClose(&halfClose);
  if (!hasCredentials()) {
    Serial.println(
        "# wifi: no credentials: copy wifi_secrets.example.h to wifi_secrets.h in "
        "firmware/src/esp32_placeholder/, fill it in and flash again");
    return;
  }
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);  // modem sleep would add up to ~100 ms to every reply
  WiFi.setAutoReconnect(true);
  WiFi.begin(ROBOSIM_WIFI_SSID, ROBOSIM_WIFI_PASSWORD);
  Serial.println("# wifi: connecting");
}
#endif

}  // namespace

void setup() {
  // 1. The driver off and STEP low before anything else (SAFETY.md rule 1).
  //    If this fails the motor never powers up; a move then latches
  //    FOLLOWING_ERROR.
  motor0.begin();

  // 2. The lock, the E-stop input, the uid.
  esp32board.begin();

  // 3. The host link (with Wi-Fi: the debug link). Buffer sizes must be set
  //    before begin().
  Serial.setRxBufferSize(board::kRxBufferBytes);
  Serial.setTxBufferSize(board::kTxBufferBytes);
  Serial.begin(board::kBaud);

  // 4. The device: the channel (encoder started, motor disabled), then the
  //    control task. From here on HELLO is answered.
  channel0.setFollowingErrorLimit(board::kFollowingErrorRad);
  device.addChannel(channel0, settings0.channelInfo());
  device.begin(transport, esp32board);
  esp32board.startControlTask(&controlTick, nullptr);

#if ROBOSIM_WIFI
  // 5. Wi-Fi, last: the motors are safe and the device runs before the radio
  //    starts. Until a host connects, the device just polls an empty link.
  startWifi();
#endif
}

void loop() {
#if ROBOSIM_WIFI
  watchWifi();
#endif
  device.poll();
}
