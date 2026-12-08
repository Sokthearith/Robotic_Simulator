#include "DCLabConfig.h"

#include <math.h>

#include "DCLabPins.h"

namespace dclab {

namespace {

constexpr int kMaxClaims = 40;

struct PinClaims {
  int pins[kMaxClaims];
  String labels[kMaxClaims];
  int count = 0;

  bool claim(int pin, PinUse use, const String& label, String& error) {
    const char* problem = pinProblem(pin, use);
    if (problem != nullptr) {
      error = label + ": GPIO " + String(pin) + " " + problem;
      return false;
    }
    for (int i = 0; i < count; i++) {
      if (pins[i] == pin) {
        error = label + ": GPIO " + String(pin) + " is already used by " + labels[i];
        return false;
      }
    }
    if (count < kMaxClaims) {
      pins[count] = pin;
      labels[count] = label;
      count++;
    }
    return true;
  }
};

bool validBitrate(uint32_t bitrate) {
  return bitrate == 125000 || bitrate == 250000 || bitrate == 500000 || bitrate == 1000000;
}

}  // namespace

bool checkConfig(JsonObjectConst config, String& error) {
  JsonArrayConst joints = config["joints"].as<JsonArrayConst>();
  if (joints.isNull() || joints.size() == 0) {
    error = "no joints defined";
    return false;
  }
  if (joints.size() > static_cast<size_t>(kMaxJoints)) {
    error = "too many joints (max " + String(kMaxJoints) + ")";
    return false;
  }

  PinClaims claims;
  bool needCan = false;
  bool needSpi = false;
  int as5600Count = 0;
  bool nodeUsed[64] = {};
  String names[kMaxJoints];
  int index = 0;

  for (JsonVariantConst item : joints) {
    JsonObjectConst joint = item.as<JsonObjectConst>();
    String name = joint["name"] | "";
    String label = "joint '" + name + "'";
    if (name.length() == 0 || name.length() > 15) {
      error = "joint " + String(index + 1) + ": name must be 1-15 characters";
      return false;
    }
    for (int i = 0; i < index; i++) {
      if (names[i] == name) {
        error = label + ": name used twice";
        return false;
      }
    }
    names[index] = name;

    const char* driver = joint["drv"]["type"] | "none";
    bool hasMotor = false;
    if (strcmp(driver, "odrive_can") == 0) {
      int node = joint["drv"]["node"] | -1;
      if (node < 0 || node > 63) {
        error = label + ": CAN node id must be 0-63";
        return false;
      }
      if (nodeUsed[node]) {
        error = label + ": CAN node id " + String(node) + " is used by two joints";
        return false;
      }
      nodeUsed[node] = true;
      needCan = true;
      hasMotor = true;
    } else if (strcmp(driver, "none") != 0) {
      error = label + ": unknown driver '" + driver + "'";
      return false;
    }

    const char* encoder = joint["enc"]["type"] | (hasMotor ? "driver" : "none");
    if (strcmp(encoder, "driver") == 0 || strcmp(encoder, "none") == 0) {
      if (!hasMotor) {
        error = label + ": needs a motor driver or an encoder";
        return false;
      }
    } else if (strcmp(encoder, "quadrature") == 0) {
      int cpr = joint["enc"]["cpr"] | 0;
      if (cpr <= 0) {
        error = label + ": counts per revolution must be > 0";
        return false;
      }
      if (!claims.claim(joint["enc"]["a"] | -1, PinUse::Input, label + " encoder A", error) ||
          !claims.claim(joint["enc"]["b"] | -1, PinUse::Input, label + " encoder B", error)) {
        return false;
      }
    } else if (strcmp(encoder, "as5047") == 0) {
      if (!claims.claim(joint["enc"]["cs"] | -1, PinUse::Output, label + " AS5047 CS", error)) {
        return false;
      }
      needSpi = true;
    } else if (strcmp(encoder, "as5600") == 0) {
      as5600Count++;
    } else {
      error = label + ": unknown encoder '" + encoder + "'";
      return false;
    }

    float gear = joint["gear"] | 1.0f;
    if (!isfinite(gear) || gear == 0.0f) {
      error = label + ": gear ratio must not be 0";
      return false;
    }
    index++;
  }

  if (as5600Count > 1) {
    error = "only one AS5600 fits on the I2C bus (fixed address 0x36)";
    return false;
  }
  if (needCan) {
    uint32_t bitrate = config["can"]["bitrate"] | 500000UL;
    if (!validBitrate(bitrate)) {
      error = "CAN bitrate must be 125000, 250000, 500000 or 1000000";
      return false;
    }
    const char* type = config["can"]["type"] | "twai";
    if (strcmp(type, "mcp2515") == 0) {
      int crystal = config["can"]["xtal"] | 8;
      if (crystal != 8 && crystal != 16 && crystal != 20) {
        error = "MCP2515 crystal must be 8, 16 or 20 MHz";
        return false;
      }
      if (!claims.claim(config["can"]["cs"] | -1, PinUse::Output, "MCP2515 CS", error)) {
        return false;
      }
      needSpi = true;
    } else if (strcmp(type, "twai") == 0) {
      if (!claims.claim(config["can"]["tx"] | -1, PinUse::Output, "CAN TX", error) ||
          !claims.claim(config["can"]["rx"] | -1, PinUse::Input, "CAN RX", error)) {
        return false;
      }
    } else {
      error = String("unknown CAN interface '") + type + "'";
      return false;
    }
  }
  if (needSpi) {
    if (!claims.claim(config["spi"]["sck"] | static_cast<int>(SCK), PinUse::Output, "SPI SCK", error) ||
        !claims.claim(config["spi"]["miso"] | static_cast<int>(MISO), PinUse::Input, "SPI MISO", error) ||
        !claims.claim(config["spi"]["mosi"] | static_cast<int>(MOSI), PinUse::Output, "SPI MOSI", error)) {
      return false;
    }
  }
  if (as5600Count > 0) {
    if (!claims.claim(config["i2c"]["sda"] | static_cast<int>(SDA), PinUse::Output, "I2C SDA", error) ||
        !claims.claim(config["i2c"]["scl"] | static_cast<int>(SCL), PinUse::Output, "I2C SCL", error)) {
      return false;
    }
  }
  return true;
}

void buildHardware(JsonObjectConst config, WebHardware& hardware) {
  JsonArrayConst joints = config["joints"].as<JsonArrayConst>();

  bool needCan = false;
  for (JsonVariantConst item : joints) {
    if (strcmp(item["drv"]["type"] | "none", "odrive_can") == 0) {
      needCan = true;
    }
  }
  Encoder::setSpiPins(config["spi"]["sck"] | -1, config["spi"]["miso"] | -1, config["spi"]["mosi"] | -1);
  if (needCan) {
    uint32_t bitrate = config["can"]["bitrate"] | 500000UL;
    if (strcmp(config["can"]["type"] | "twai", "mcp2515") == 0) {
      uint32_t crystalHz = static_cast<uint32_t>(config["can"]["xtal"] | 8) * 1000000UL;
      hardware.bus = new CanBus(CanBus::mcp2515(config["can"]["cs"] | -1, bitrate, crystalHz));
    } else {
      hardware.bus = new CanBus(config["can"]["tx"] | -1, config["can"]["rx"] | -1, bitrate);
    }
  }
  Encoder::setI2cPins(config["i2c"]["sda"] | -1, config["i2c"]["scl"] | -1);

  for (JsonVariantConst item : joints) {
    if (hardware.jointCount >= kMaxJoints) {
      break;
    }
    WebJoint& joint = hardware.joints[hardware.jointCount++];
    strncpy(joint.name, item["name"] | "joint", sizeof(joint.name) - 1);

    if (strcmp(item["drv"]["type"] | "none", "odrive_can") == 0) {
      joint.motor = new ODriveMotor(*hardware.bus, static_cast<uint8_t>(item["drv"]["node"] | 0));
    }

    const char* type = item["enc"]["type"] | "none";
    if (strcmp(type, "quadrature") == 0) {
      joint.encoder = new Encoder(Encoder::quadrature(item["enc"]["a"] | -1, item["enc"]["b"] | -1, item["enc"]["cpr"] | 0UL));
    } else if (strcmp(type, "as5047") == 0) {
      joint.encoder = new Encoder(Encoder::as5047(item["enc"]["cs"] | -1));
    } else if (strcmp(type, "as5600") == 0) {
      joint.encoder = new Encoder(Encoder::as5600());
    }
    if (joint.encoder != nullptr) {
      joint.encoder->reversed(item["enc"]["rev"] | false);
    }

    joint.gear = item["gear"] | 1.0f;
    joint.direction = (item["dir"] | 1) < 0 ? -1.0f : 1.0f;
    joint.offset = item["offset"] | 0.0f;
    joint.min = item["min"] | 0.0f;
    joint.max = item["max"] | 0.0f;
    joint.maxVelocity = item["vmax"] | 0.0f;
  }
}

void writeConfig(JsonObject config, const Joint* joints, int count, const CanBus* bus, const char* transceiver) {
  config["v"] = 1;
  config["board"] = chipName();
  bool usesSpi = false;
  if (bus != nullptr) {
    JsonObject can = config["can"].to<JsonObject>();
    if (bus->interface() == CanBus::Interface::Mcp2515) {
      can["type"] = "mcp2515";
      can["cs"] = bus->csPin();
      can["xtal"] = bus->crystalHz() / 1000000UL;
      usesSpi = true;
    } else {
      can["type"] = "twai";
      can["tx"] = bus->txPin();
      can["rx"] = bus->rxPin();
    }
    can["bitrate"] = bus->bitrate();
    if (transceiver != nullptr && transceiver[0] != '\0') {
      can["xcvr"] = transceiver;
    }
  }

  bool usesI2c = false;
  JsonArray list = config["joints"].to<JsonArray>();
  for (int i = 0; i < count; i++) {
    const Joint& joint = joints[i];
    JsonObject item = list.add<JsonObject>();
    item["name"] = joint.name();

    JsonObject driver = item["drv"].to<JsonObject>();
    if (joint.motor() != nullptr) {
      driver["type"] = "odrive_can";
      driver["node"] = joint.motor()->nodeId();
    } else {
      driver["type"] = "none";
    }

    JsonObject encoder = item["enc"].to<JsonObject>();
    if (joint.hasExternalEncoder()) {
      const Encoder* source = joint.encoder();
      encoder["type"] = source->typeName();
      if (source->type() == EncoderType::Quadrature) {
        encoder["a"] = source->pinA();
        encoder["b"] = source->pinB();
        encoder["cpr"] = source->countsPerRev();
      } else if (source->type() == EncoderType::AS5047) {
        encoder["cs"] = source->chipSelectPin();
        usesSpi = true;
      } else if (source->type() == EncoderType::AS5600) {
        usesI2c = true;
      }
      if (source->isReversed()) {
        encoder["rev"] = true;
      }
    } else {
      encoder["type"] = joint.motor() != nullptr ? "driver" : "none";
    }

    item["gear"] = joint.gear();
    item["dir"] = joint.direction() < 0 ? -1 : 1;
    item["offset"] = joint.offsetRad();
    item["min"] = joint.minRad();
    item["max"] = joint.maxRad();
    item["vmax"] = joint.maxVelocityRad();
  }

  if (usesSpi) {
    JsonObject spi = config["spi"].to<JsonObject>();
    spi["sck"] = Encoder::spiSck();
    spi["miso"] = Encoder::spiMiso();
    spi["mosi"] = Encoder::spiMosi();
  }
  if (usesI2c) {
    JsonObject i2c = config["i2c"].to<JsonObject>();
    i2c["sda"] = Encoder::i2cSda();
    i2c["scl"] = Encoder::i2cScl();
  }
}

}  // namespace dclab
