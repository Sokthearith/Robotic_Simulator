// CAN bus for the ODrive motors. Two kinds of hardware are supported:
//
//   1. ESP32 built-in CAN (TWAI) + a 3.3 V transceiver (SN65HVD230, TJA1051T/3, MCP2562, ...):
//        CanBus can(5, 4, 500000);                       // TX pin, RX pin, bit/s
//
//   2. MCP2515 SPI CAN module (the common blue MCP2515 + TJA1050 board):
//        CanBus can = CanBus::mcp2515(5, 250000, 8000000); // CS pin, bit/s, crystal on the module (Hz)
//      SCK/MISO/MOSI are the shared SPI pins (Encoder::setSpiPins, default = board SPI pins).
//      Needs the "autowp-mcp2515" library (Library Manager: "mcp2515 autowp").
#pragma once

#include <Arduino.h>

class MCP2515;   // from the autowp-mcp2515 library

namespace dclab {

class CanListener {
 public:
  virtual ~CanListener() = default;
  virtual void onCanFrame(uint32_t id, const uint8_t* data, uint8_t length, bool remote) = 0;

 private:
  friend class CanBus;
  CanListener* nextListener_ = nullptr;
  bool registered_ = false;
};

class CanBus {
 public:
  enum class Interface : uint8_t {
    Twai,
    Mcp2515,
  };

  CanBus(int txPin, int rxPin, uint32_t bitrate = 500000);
  static CanBus mcp2515(int csPin, uint32_t bitrate = 500000, uint32_t crystalHz = 8000000);

  bool begin();  // safe to call more than once
  bool send(uint32_t id, const void* data, uint8_t length, bool remote = false);
  void poll();   // receive frames, watch the error state; robot.update() calls this
  void addListener(CanListener* listener);

  Interface interface() const { return interface_; }
  bool running() const { return running_; }
  const char* stateName() const;
  const char* lastError() const { return error_; }
  int txPin() const { return txPin_; }
  int rxPin() const { return rxPin_; }
  int csPin() const { return csPin_; }
  uint32_t crystalHz() const { return crystalHz_; }
  uint32_t bitrate() const { return bitrate_; }

  uint32_t framesSent() const { return txCount_; }
  uint32_t framesReceived() const { return rxCount_; }
  uint32_t framesDropped() const { return txDropped_; }
  uint32_t busOffCount() const { return busOffCount_; }
  uint32_t txErrorCounter() const { return txErrors_; }
  uint32_t rxErrorCounter() const { return rxErrors_; }

  // ODrive heartbeats seen on the bus, by node id (0-63). Used for the CAN scan.
  uint32_t nodeLastSeenMs(uint8_t node) const { return node < 64 ? nodeSeenMs_[node] : 0; }
  uint8_t nodeState(uint8_t node) const { return node < 64 ? nodeState_[node] : 0; }
  uint32_t nodeError(uint8_t node) const { return node < 64 ? nodeError_[node] : 0; }

 private:
  CanBus() = default;
  void dispatch(uint32_t id, const uint8_t* data, uint8_t length, bool remote);
  bool beginTwai();
  bool beginMcp2515();
  bool sendTwai(uint32_t id, const void* data, uint8_t length, bool remote);
  bool sendMcp2515(uint32_t id, const void* data, uint8_t length, bool remote);
  void pollTwai();
  void pollMcp2515();

  Interface interface_ = Interface::Twai;
  int txPin_ = -1;
  int rxPin_ = -1;
  int csPin_ = -1;
  uint32_t crystalHz_ = 8000000;
  uint32_t bitrate_ = 500000;
  MCP2515* mcp_ = nullptr;

  bool installed_ = false;
  bool running_ = false;
  uint8_t state_ = 0;   // 0 stopped, 1 running, 2 error-passive, 3 bus-off, 4 recovering
  const char* error_ = "not started";
  CanListener* listeners_ = nullptr;

  uint32_t txCount_ = 0;
  uint32_t rxCount_ = 0;
  uint32_t txDropped_ = 0;
  uint32_t busOffCount_ = 0;
  uint32_t txErrors_ = 0;
  uint32_t rxErrors_ = 0;
  uint32_t lastStatusMs_ = 0;

  uint32_t nodeSeenMs_[64] = {};
  uint8_t nodeState_[64] = {};
  uint32_t nodeError_[64] = {};
};

}  // namespace dclab
