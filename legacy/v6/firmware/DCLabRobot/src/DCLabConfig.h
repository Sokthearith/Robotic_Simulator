// Hardware configuration as JSON (the same format the studio website sends):
//
// {"v":1,"board":"esp32",
//  "can":{"type":"twai","tx":5,"rx":4,"bitrate":500000,"xcvr":"SN65HVD230"},
//     or {"type":"mcp2515","cs":5,"xtal":8,"bitrate":250000}  (MCP2515 module on the SPI bus below)
//  "spi":{"sck":18,"miso":19,"mosi":23},
//  "i2c":{"sda":21,"scl":22},
//  "joints":[{"name":"base","drv":{"type":"odrive_can","node":0},"enc":{"type":"driver"},
//             "gear":10,"dir":1,"offset":0,"min":-3.14,"max":3.14,"vmax":6.28}]}
//
// drv.type: "odrive_can" | "none"
// enc.type: "driver" (ODrive's own encoder) | "quadrature" {a,b,cpr} | "as5047" {cs} | "as5600" | "none"
//           optional "rev": true reverses an external encoder
#pragma once

#include <Arduino.h>
#include <ArduinoJson.h>

#include "DCLabCan.h"
#include "DCLabEncoder.h"
#include "DCLabJoint.h"
#include "DCLabODrive.h"

namespace dclab {

struct WebJoint {
  char name[16] = "";
  ODriveMotor* motor = nullptr;
  Encoder* encoder = nullptr;
  float gear = 1.0f;
  float direction = 1.0f;
  float offset = 0.0f;
  float min = 0.0f;
  float max = 0.0f;
  float maxVelocity = 0.0f;
};

struct WebHardware {
  CanBus* bus = nullptr;
  WebJoint joints[kMaxJoints];
  int jointCount = 0;
};

// Checks names, driver/encoder types, CAN node ids and every pin (valid, not reserved, not used twice).
bool checkConfig(JsonObjectConst config, String& error);

// Creates the objects for a configuration that passed checkConfig().
void buildHardware(JsonObjectConst config, WebHardware& hardware);

// Describes hardware declared in a sketch in the same JSON format.
void writeConfig(JsonObject config, const Joint* joints, int count, const CanBus* bus, const char* transceiver);

}  // namespace dclab
