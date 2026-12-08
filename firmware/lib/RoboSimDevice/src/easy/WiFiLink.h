// robot.beginWiFi(): the protocol over TCP on an ESP32 (ADR-0010), as the
// esp32_placeholder_wifi app does it, for the simple API. Header-only and
// included by RoboSim.h, so only a sketch pulls in <WiFi.h>.
//
// - The board joins the network in the background (it reconnects by itself)
//   and listens on TCP `port` (5757) once it is up; one computer at a time,
//   a second one gets "# busy".
// - The USB serial port (115200 baud) carries only "# wifi: ..." and
//   "# robosim: ..." lines: whether Wi-Fi is up, the address to connect to.
// - Anyone on the network can connect (no password in protocol v0): use it
//   on a network you trust (SAFETY.md §4).
#pragma once

#include "Platform.h"

#if ROBOSIM_EASY_PLATFORM == ROBOSIM_EASY_PLATFORM_ESP32

#include <Arduino.h>
#include <WiFi.h>
#include <lwip/sockets.h>
#include <string.h>

#include "../transport/TcpServerTransport.h"
#include "Robot.h"

namespace robosim {
namespace easy {
namespace detail {

class WiFiLink {
 public:
  static constexpr unsigned long kCheckMs = 250;  // how often update() looks at the Wi-Fi state

  WiFiLink() : transport_(server_, &millis) {
    transport_.setOnAccept(&onAccept);
    transport_.setHalfClose(&halfClose);
  }

  ITransport& transport() { return transport_; }

  bool begin(const char* ssid, const char* password, uint16_t port) {
    port_ = port;
    if (ssid == nullptr || ssid[0] == '\0' || strcmp(ssid, "your-ssid") == 0) {
      Serial.println("# wifi: no network name: fill in wifi_secrets.h and upload again");
      return false;
    }
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);  // modem sleep would add up to ~100 ms to every reply
    WiFi.setAutoReconnect(true);
    WiFi.begin(ssid, password);
    Serial.println("# wifi: connecting");
    return true;
  }

  /// Start the server once Wi-Fi is up, and say when it comes and goes. Never blocks.
  void watch() {
    const unsigned long now = millis();
    if (now - checked_ms_ < kCheckMs) return;
    checked_ms_ = now;
    const bool up = WiFi.status() == WL_CONNECTED;
    if (up == up_) return;
    up_ = up;
    if (!up) {
      Serial.println("# wifi: disconnected, reconnecting");
      return;
    }
    if (!server_started_) {
      server_.setNoDelay(true);
      server_.begin(port_);
      server_started_ = true;
    }
    const IPAddress ip = WiFi.localIP();
    Serial.printf("# wifi: connected; connect the app to %u.%u.%u.%u:%u\n", ip[0], ip[1], ip[2],
                  ip[3], static_cast<unsigned>(port_));
  }

 private:
  /// Replies go out at once, and a computer that vanished without closing is
  /// noticed in about 5 s. The motors don't wait for that: the watchdog stops
  /// them after watchdog_ms of silence, as over serial.
  static void onAccept(WiFiClient& client) {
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
    Serial.printf("# tcp: %u.%u.%u.%u connected\n", ip[0], ip[1], ip[2], ip[3]);
  }
  /// After "# busy": close our sending side, so the client reads the line.
  static void halfClose(WiFiClient& client) {
    if (client.fd() >= 0) shutdown(client.fd(), SHUT_WR);
  }

  WiFiServer server_;
  TcpServerTransport<WiFiServer, WiFiClient> transport_;
  uint16_t port_ = Robot::kDefaultPort;
  unsigned long checked_ms_ = 0;
  bool up_ = false;
  bool server_started_ = false;
};

/// Made on first use, so a sketch without Wi-Fi never builds a server.
inline WiFiLink& wifiLink() {
  static WiFiLink link;
  return link;
}

}  // namespace detail

inline bool Robot::beginWiFi(const char* ssid, const char* password, uint16_t port) {
  Serial.begin(115200);
  debug_link_.bind(Serial);
  debug_ = &debug_link_;
  detail::WiFiLink& link = detail::wifiLink();
  link.begin(ssid, password, port);  // no credentials: said on Serial; the robot still runs
  idle_hook_ = [](Robot&) { detail::wifiLink().watch(); };
  return begin(link.transport());
}

}  // namespace easy
}  // namespace robosim

#endif  // ROBOSIM_EASY_PLATFORM_ESP32
