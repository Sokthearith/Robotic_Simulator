#include "DCLabConfig.h"

#include <math.h>

#include "DCLabPins.h"

namespace dclab {

namespace {

constexpr int kMaxClaims = 48;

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

  // Optional pin: -1 means "not connected"
  bool claimOptional(int pin, PinUse use, const String& label, String& error) {
    return pin < 0 || claim(pin, use, label, error);
  }
};

bool validBitrate(uint32_t bitrate) {
  return bitrate == 125000 || bitrate == 250000 || bitrate == 500000 || bitrate == 1000000;
}

bool isLocalDriver(const char* driver) {
  return strcmp(driver, "stepdir") == 0 || strcmp(driver, "dc") == 0 || strcmp(driver, "servo") == 0;
}

// Checks one encoder description (joint encoder or motor encoder).
bool checkEncoder(JsonObjectConst enc, const String& label, PinClaims& claims, bool& needSpi, int& as5600Count, String& error) {
  const char* type = enc["type"] | "none";
  if (strcmp(type, "quadrature") == 0) {
    int cpr = enc["cpr"] | 0;
    if (cpr <= 0) {
      error = label + ": counts per revolution must be > 0";
      return false;
    }
    return claims.claim(enc["a"] | -1, PinUse::Input, label + " A", error) &&
           claims.claim(enc["b"] | -1, PinUse::Input, label + " B", error);
  }
  if (strcmp(type, "as5047") == 0) {
    needSpi = true;
    return claims.claim(enc["cs"] | -1, PinUse::Output, label + " AS5047 CS", error);
  }
  if (strcmp(type, "as5600") == 0) {
    as5600Count++;
    return true;
  }
  if (strcmp(type, "none") == 0 || strcmp(type, "driver") == 0) {
    return true;
  }
  error = label + ": unknown encoder '" + type + "'";
  return false;
}

bool checkGains(JsonObjectConst pid, const String& label, String& error) {
  if (pid.isNull()) {
    return true;
  }
  const char* names[] = {"kp", "ki", "kd", "kff", "imax", "omax"};
  for (const char* name : names) {
    JsonVariantConst value = pid[name];
    if (value.isNull()) {
      continue;
    }
    float number = value.as<float>();
    if (!isfinite(number) || (number < 0.0f && strcmp(name, "kff") != 0)) {
      error = label + ": PID " + name + " must be a number >= 0";
      return false;
    }
  }
  return true;
}

Encoder* makeEncoder(JsonObjectConst enc) {
  const char* type = enc["type"] | "none";
  Encoder* encoder = nullptr;
  if (strcmp(type, "quadrature") == 0) {
    encoder = new Encoder(Encoder::quadrature(enc["a"] | -1, enc["b"] | -1, enc["cpr"] | 0UL));
  } else if (strcmp(type, "as5047") == 0) {
    encoder = new Encoder(Encoder::as5047(enc["cs"] | -1));
  } else if (strcmp(type, "as5600") == 0) {
    encoder = new Encoder(Encoder::as5600());
  }
  if (encoder != nullptr) {
    encoder->reversed(enc["rev"] | false);
    if (enc["zero"].is<float>()) {
      encoder->setZeroOffset(enc["zero"].as<float>());
    }
  }
  return encoder;
}

void describeEncoder(JsonObject out, const Encoder* source, bool& usesSpi, bool& usesI2c) {
  out["type"] = source->typeName();
  if (source->type() == EncoderType::Quadrature) {
    out["a"] = source->pinA();
    out["b"] = source->pinB();
    out["cpr"] = source->countsPerRev();
  } else if (source->type() == EncoderType::AS5047) {
    out["cs"] = source->chipSelectPin();
    usesSpi = true;
  } else if (source->type() == EncoderType::AS5600) {
    usesI2c = true;
  }
  if (source->isReversed()) {
    out["rev"] = true;
  }
  if (source->zeroOffset() != 0.0f) {
    out["zero"] = source->zeroOffset();
  }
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
  int localCount = 0;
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

    JsonObjectConst drv = joint["drv"].as<JsonObjectConst>();
    const char* driver = drv["type"] | "none";
    bool hasMotor = false;
    bool local = false;
    if (strcmp(driver, "odrive_can") == 0) {
      int node = drv["node"] | -1;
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
    } else if (strcmp(driver, "stepdir") == 0) {
      if (!claims.claim(drv["step"] | -1, PinUse::Output, label + " STEP", error) ||
          !claims.claim(drv["dir"] | -1, PinUse::Output, label + " DIR", error) ||
          !claims.claimOptional(drv["en"] | -1, PinUse::Output, label + " EN", error)) {
        return false;
      }
      float spr = drv["spr"] | 0.0f;
      if (!(spr > 0.0f)) {
        error = label + ": steps per motor revolution must be > 0 (e.g. 200 x 16 = 3200)";
        return false;
      }
      hasMotor = local = true;
    } else if (strcmp(driver, "dc") == 0) {
      const char* mode = drv["mode"] | "pwm_dir";
      if (strcmp(mode, "pwm_dir") == 0) {
        if (!claims.claim(drv["pwm"] | -1, PinUse::Output, label + " PWM", error) ||
            !claims.claim(drv["dir"] | -1, PinUse::Output, label + " DIR", error) ||
            !claims.claimOptional(drv["en"] | -1, PinUse::Output, label + " EN", error)) {
          return false;
        }
      } else if (strcmp(mode, "in_in") == 0) {
        if (!claims.claim(drv["in1"] | -1, PinUse::Output, label + " IN1", error) ||
            !claims.claim(drv["in2"] | -1, PinUse::Output, label + " IN2", error)) {
          return false;
        }
      } else {
        error = label + ": DC mode must be pwm_dir or in_in";
        return false;
      }
      uint32_t hz = drv["hz"] | 20000UL;
      if (hz < 100 || hz > 40000) {
        error = label + ": PWM frequency must be 100-40000 Hz";
        return false;
      }
      hasMotor = local = true;
    } else if (strcmp(driver, "servo") == 0) {
      // RC servo: signal pin only (the servo has its own driver; it is powered separately)
      if (!claims.claim(drv["pin"] | -1, PinUse::Output, label + " servo signal", error)) {
        return false;
      }
      int minUs = drv["min_us"] | 1000;
      int maxUs = drv["max_us"] | 2000;
      if (minUs < 400 || maxUs > 2600 || minUs >= maxUs) {
        error = label + ": servo pulse must be 400-2600 us with min < max";
        return false;
      }
      float range = drv["range"] | 1.5707963f;
      if (!(range > 0.0f) || range > 6.2832f) {
        error = label + ": servo travel must be 0-2 pi rad";
        return false;
      }
      if (!joint["menc"].isNull() && strcmp(joint["menc"]["type"] | "none", "none") != 0) {
        error = label + ": an RC servo closes its loop inside - no motor encoder";
        return false;
      }
      if (strcmp(joint["fb"] | "motor", "joint") == 0) {
        error = label + ": an RC servo cannot follow an external encoder";
        return false;
      }
      hasMotor = local = true;
    } else if (strcmp(driver, "none") != 0) {
      error = label + ": unknown driver '" + driver + "'";
      return false;
    }
    if (local && ++localCount > kMaxLocalMotors) {
      error = "too many ESP32-driven motors (max " + String(kMaxLocalMotors) + ")";
      return false;
    }

    JsonObjectConst menc = joint["menc"].as<JsonObjectConst>();
    const char* motorEncoder = menc["type"] | "none";
    if (!menc.isNull() && strcmp(motorEncoder, "none") != 0) {
      if (!local) {
        error = label + ": a motor encoder is only used with a Step/Dir or DC motor";
        return false;
      }
      if (strcmp(motorEncoder, "driver") == 0 ||
          !checkEncoder(menc, label + " motor encoder", claims, needSpi, as5600Count, error)) {
        if (error.length() == 0) {
          error = label + ": motor encoder type must be quadrature, as5047 or as5600";
        }
        return false;
      }
    }
    if (strcmp(driver, "dc") == 0 && (menc.isNull() || strcmp(motorEncoder, "none") == 0)) {
      const char* enc = joint["enc"]["type"] | "none";
      if (strcmp(joint["fb"] | "motor", "joint") != 0 || strcmp(enc, "none") == 0 || strcmp(enc, "driver") == 0) {
        error = label + ": a DC motor needs an encoder (motor encoder, or a joint encoder with feedback 'joint')";
        return false;
      }
    }

    const char* encoder = joint["enc"]["type"] | (hasMotor ? "driver" : "none");
    if (strcmp(encoder, "driver") == 0 || strcmp(encoder, "none") == 0) {
      if (!hasMotor) {
        error = label + ": needs a motor driver or an encoder";
        return false;
      }
    } else if (!checkEncoder(joint["enc"].as<JsonObjectConst>(), label + " encoder", claims, needSpi, as5600Count, error)) {
      return false;
    }

    const char* feedback = joint["fb"] | "motor";
    if (strcmp(feedback, "joint") == 0) {
      bool external = strcmp(encoder, "quadrature") == 0 || strcmp(encoder, "as5047") == 0 || strcmp(encoder, "as5600") == 0;
      if (!local || !external) {
        error = label + ": feedback 'joint' needs a Step/Dir or DC motor and a joint encoder";
        return false;
      }
    } else if (strcmp(feedback, "motor") != 0) {
      error = label + ": feedback must be 'motor' or 'joint'";
      return false;
    }
    if (!checkGains(joint["pid"].as<JsonObjectConst>(), label, error)) {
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

    JsonObjectConst drv = item["drv"].as<JsonObjectConst>();
    const char* driver = drv["type"] | "none";
    if (strcmp(driver, "odrive_can") == 0) {
      joint.motor = new ODriveMotor(*hardware.bus, static_cast<uint8_t>(drv["node"] | 0));
    } else if (isLocalDriver(driver)) {
      LocalMotor* motor;
      if (strcmp(driver, "servo") == 0) {
        motor = new LocalMotor(LocalMotor::servo(drv["pin"] | -1, drv["min_us"] | 1000, drv["max_us"] | 2000, drv["range"] | 1.5707963f));
      } else if (strcmp(driver, "stepdir") == 0) {
        motor = new LocalMotor(LocalMotor::stepDir(drv["step"] | -1, drv["dir"] | -1, drv["en"] | -1, drv["spr"] | 200.0f));
        motor->enableActiveHigh(drv["en_hi"] | false);
        if (!drv["max_sps"].isNull()) {
          motor->maxStepRate(drv["max_sps"] | 20000.0f);
        }
      } else if (strcmp(drv["mode"] | "pwm_dir", "in_in") == 0) {
        motor = new LocalMotor(LocalMotor::dcInIn(drv["in1"] | -1, drv["in2"] | -1, drv["hz"] | 20000UL));
      } else {
        motor = new LocalMotor(LocalMotor::dcPwmDir(drv["pwm"] | -1, drv["dir"] | -1, drv["en"] | -1, drv["hz"] | 20000UL));
      }
      motor->reversed(drv["rev"] | false);
      Encoder* motorEncoder = makeEncoder(item["menc"].as<JsonObjectConst>());
      if (motorEncoder != nullptr) {
        motor->encoder(*motorEncoder);
      }
      JsonObjectConst pid = item["pid"].as<JsonObjectConst>();
      if (!pid.isNull()) {
        String ignored;
        motor->setGains(pid, ignored);
      }
      joint.motor = motor;
    }

    joint.encoder = makeEncoder(item["enc"].as<JsonObjectConst>());
    joint.gear = item["gear"] | 1.0f;
    joint.direction = (item["dir"] | 1) < 0 ? -1.0f : 1.0f;
    joint.offset = item["offset"] | 0.0f;
    joint.min = item["min"] | 0.0f;
    joint.max = item["max"] | 0.0f;
    joint.maxVelocity = item["vmax"] | 0.0f;
    joint.maxAcceleration = item["amax"] | 0.0f;
    joint.followingError = item["ferr"] | (joint.motor != nullptr && joint.motor->asODrive() == nullptr ? 0.5f : 0.0f);
    joint.feedback = strcmp(item["fb"] | "motor", "joint") == 0 ? Feedback::Joint : Feedback::Motor;
    joint.home = item["home"].is<float>() ? item["home"].as<float>() : NAN;
  }
}

void writeConfig(JsonObject config, const Joint* joints, int count, const CanBus* bus, const char* transceiver) {
  config["v"] = 2;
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
    const LocalMotor* local = nullptr;
    if (joint.odrive() != nullptr) {
      driver["type"] = "odrive_can";
      driver["node"] = joint.odrive()->nodeId();
    } else if (joint.motor() != nullptr) {
      local = static_cast<const LocalMotor*>(joint.motor());
      if (local->kind() == LocalMotor::Kind::StepDir) {
        driver["type"] = "stepdir";
        driver["step"] = local->pin(0);
        driver["dir"] = local->pin(1);
        driver["en"] = local->pin(2);
        driver["spr"] = local->stepsPerRev();
        if (local->enableIsActiveHigh()) {
          driver["en_hi"] = true;
        }
      } else if (local->kind() == LocalMotor::Kind::Servo) {
        driver["type"] = "servo";
        driver["pin"] = local->pin(0);
        driver["min_us"] = local->servoMinUs();
        driver["max_us"] = local->servoMaxUs();
        driver["range"] = local->servoTravel();
      } else {
        driver["type"] = "dc";
        driver["mode"] = local->kindName();
        if (local->kind() == LocalMotor::Kind::DcPwmDir) {
          driver["pwm"] = local->pin(0);
          driver["dir"] = local->pin(1);
          driver["en"] = local->pin(2);
        } else {
          driver["in1"] = local->pin(0);
          driver["in2"] = local->pin(1);
        }
        driver["hz"] = local->pwmHz();
      }
      if (local->isReversed()) {
        driver["rev"] = true;
      }
      if (local->motorEncoder() != nullptr) {
        describeEncoder(item["menc"].to<JsonObject>(), local->motorEncoder(), usesSpi, usesI2c);
      }
      if (local->controlKind() == ControlKind::LocalPid) {
        local->writeGains(item["pid"].to<JsonObject>());
      }
      item["fb"] = joint.feedbackSource() == Feedback::Joint ? "joint" : "motor";
    } else {
      driver["type"] = "none";
    }

    JsonObject encoder = item["enc"].to<JsonObject>();
    if (joint.hasExternalEncoder()) {
      describeEncoder(encoder, joint.encoder(), usesSpi, usesI2c);
    } else {
      encoder["type"] = joint.motor() != nullptr ? "driver" : "none";
    }

    item["gear"] = joint.gear();
    item["dir"] = joint.direction() < 0 ? -1 : 1;
    item["offset"] = joint.offsetRad();
    item["min"] = joint.minRad();
    item["max"] = joint.maxRad();
    item["vmax"] = joint.maxVelocityRad();
    if (joint.maxAccelerationRad() > 0.0f) {
      item["amax"] = joint.maxAccelerationRad();
    }
    if (local != nullptr) {
      item["ferr"] = joint.followingErrorRad();
    }
    if (isfinite(joint.homeRad())) {
      item["home"] = joint.homeRad();
    }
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
