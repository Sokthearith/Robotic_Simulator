// TcpServerTransport: the device end of a TCP link (Wi-Fi boards, ADR-0010),
// as an ITransport over the Arduino WiFiServer / WiFiClient API.
//
// A template on the server and client types, so the library never includes a
// board's Wi-Fi header: the application does, and names the types.
//
//     #include <WiFi.h>
//     #include <transport/TcpServerTransport.h>
//
//     WiFiServer server(robosim::tcp::kDefaultPort);
//     robosim::TcpServerTransport<WiFiServer, WiFiClient> transport(server, &millis);
//
//     setup:  server.begin();  device.begin(transport, board);
//     loop:   device.poll();   // available() accepts and looks after clients
//
// It works with any core whose server has `accept()` and whose client has
// `available()`, `read()`, `read(buf, len)`, `write(buf, len)`, `flush()`,
// `connected()`, `stop()` and a bool conversion: Arduino-ESP32 and
// arduino-pico (Pico W) both do.
//
// The rules (TcpCommon.h): one client at a time; a second connection gets
// `# busy` and is closed; a client that goes away frees the slot for the
// next one, and the device's watchdog stops the motors as over serial.
//
// Turning a client away: the busy line is written and flushed; then, if the
// application gave a half-close function (setHalfClose(); the ESP32 one calls
// lwip shutdown(fd, SHUT_WR)), the sending side is closed. The Arduino
// client API itself can't close one direction, so without it the client is
// only flushed. Either way the client is then kept in a small "leaving" list:
// each poll reads and discards its bytes (it may have sent HELLO already) and
// it is stopped once it has closed or after tcp::kBusyLingerMs. Nothing here
// waits: poll() never blocks, so the connected client is never held up.
//
// No heap: the clients are held by value in fixed slots. (A core may allocate
// inside accept() for its own socket state; that is the core's, not ours.)
// Single-threaded, like the device's poll(): call it from one task only.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "../device/ITransport.h"
#include "TcpCommon.h"

namespace robosim {

template <typename Server, typename Client, size_t kMaxLeaving = 2>
class TcpServerTransport : public ITransport {
  static_assert(kMaxLeaving >= 1, "TcpServerTransport needs a slot for a turned-away client");

 public:
  /// A millisecond clock (Arduino's millis()).
  using Millis = unsigned long (*)();
  /// Something done to a client: set socket options, close its sending side.
  using ClientFn = void (*)(Client&);

  /// New connections accepted per poll at most; more wait for the next poll.
  static constexpr int kMaxAcceptsPerPoll = 4;

  /// `server` must have begun listening (or begin later: until then nobody connects).
  TcpServerTransport(Server& server, Millis millis) : server_(server), millis_(millis) {}

  TcpServerTransport(const TcpServerTransport&) = delete;
  TcpServerTransport& operator=(const TcpServerTransport&) = delete;

  /// Called on every client that is served, as it is accepted (e.g. TCP_NODELAY, keepalive).
  void setOnAccept(ClientFn fn) { on_accept_ = fn; }
  /// Closes a turned-away client's sending side (shutdown(fd, SHUT_WR)) after `# busy`.
  void setHalfClose(ClientFn fn) { half_close_ = fn; }

  /// Look after the connections: notice a client that went away, accept a
  /// new one or turn it away, and close turned-away clients that are done.
  /// available() calls it, so device.poll() is enough; never blocks.
  void poll() {
    const unsigned long now = millis_();
    if (has_client_ && client_.available() <= 0 && !client_.connected()) dropClient();
    for (int i = 0; i < kMaxAcceptsPerPoll; ++i) {
      Client incoming = server_.accept();
      if (!incoming) break;
      if (has_client_) {
        turnAway(incoming, now);
        continue;
      }
      client_ = incoming;
      has_client_ = true;
      ++clients_;
      if (on_accept_ != nullptr) on_accept_(client_);
    }
    for (size_t i = 0; i < kMaxLeaving; ++i) {
      Leaving& l = leaving_[i];
      if (!l.used) continue;
      discardInput(l.client);
      if (!l.client.connected() || now - l.since >= tcp::kBusyLingerMs) release(l);
    }
  }

  /// Whether a client is connected now.
  bool connected() const { return has_client_; }
  /// Clients served so far (turned-away ones not counted).
  uint32_t clients() const override { return clients_; }
  /// Connections answered `# busy` because a client was already connected.
  uint32_t turnedAway() const { return turned_away_; }
  /// Turned-away clients not closed yet.
  size_t leaving() const {
    size_t n = 0;
    for (size_t i = 0; i < kMaxLeaving; ++i) n += leaving_[i].used ? 1 : 0;
    return n;
  }

  // ITransport
  int available() override {
    poll();
    if (newline_pending_) return 1;
    if (!has_client_) return 0;
    const int n = client_.available();
    return n > 0 ? n : 0;
  }

  int read() override {
    if (newline_pending_) {  // ends a line the last client left half-written
      newline_pending_ = false;
      return '\n';
    }
    if (!has_client_ || client_.available() <= 0) return -1;
    return client_.read();
  }

  /// To the connected client. With none, the bytes are gone, as on a UART
  /// with no cable: that isn't an error, so all of them count as taken.
  size_t write(const uint8_t* data, size_t length) override {
    if (!has_client_) return length;
    return client_.write(data, length);
  }

 private:
  struct Leaving {
    Client client;
    unsigned long since = 0;
    bool used = false;
  };

  void dropClient() {
    client_.stop();
    client_ = Client();
    has_client_ = false;
    newline_pending_ = true;
  }

  void turnAway(Client& incoming, unsigned long now) {
    ++turned_away_;
    Leaving* slot = nullptr;
    for (size_t i = 0; i < kMaxLeaving && slot == nullptr; ++i) {
      if (!leaving_[i].used) slot = &leaving_[i];
    }
    if (slot == nullptr) {  // all full: the one that has waited longest goes now
      slot = &leaving_[0];
      for (size_t i = 1; i < kMaxLeaving; ++i) {
        if (now - leaving_[i].since > now - slot->since) slot = &leaving_[i];
      }
      release(*slot);
    }
    incoming.write(reinterpret_cast<const uint8_t*>(tcp::kBusyLine), tcp::kBusyLineLength);
    incoming.flush();
    if (half_close_ != nullptr) half_close_(incoming);
    slot->client = incoming;
    slot->since = now;
    slot->used = true;
  }

  void release(Leaving& l) {
    discardInput(l.client);
    l.client.stop();
    l.client = Client();
    l.used = false;
  }

  /// Read and throw away what a turned-away client sent (a bounded amount per poll).
  static void discardInput(Client& c) {
    uint8_t sink[64];
    for (int round = 0; round < 8; ++round) {
      const int n = c.available();
      if (n <= 0) return;
      c.read(sink, static_cast<size_t>(n) < sizeof(sink) ? static_cast<size_t>(n) : sizeof(sink));
    }
  }

  Server& server_;
  Millis millis_;
  ClientFn on_accept_ = nullptr;
  ClientFn half_close_ = nullptr;
  Client client_;
  bool has_client_ = false;
  bool newline_pending_ = false;
  uint32_t clients_ = 0;
  uint32_t turned_away_ = 0;
  Leaving leaving_[kMaxLeaving];
};

}  // namespace robosim
