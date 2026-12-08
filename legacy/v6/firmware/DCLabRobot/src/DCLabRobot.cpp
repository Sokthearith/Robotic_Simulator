#include "DCLabRobot.h"

#include <Preferences.h>
#include <math.h>
#include <stdarg.h>

#include "DCLabConfig.h"
#include "DCLabProtocol.h"

dclab::Robot robot;

namespace dclab {

namespace {

constexpr uint32_t kWatchdogMs = 500;
constexpr uint32_t kFeedbackPeriodMs = 10;
constexpr uint32_t kVbusPeriodMs = 1000;
constexpr uint32_t kStatusPeriodMs = 1000;
constexpr uint32_t kFaultGraceMs = 1500;
constexpr const char* kPrefsNamespace = "dclab";
constexpr const char* kPrefsKey = "cfg";

enum FaultCode : uint8_t {
  kNoFault = 0,
  kDriverError,
  kDriverOffline,
  kEncoderFault,
};

Joint g_invalidJoint;
char g_frame[4096];

void appendNumber(char* buffer, size_t size, size_t& used, float value, int decimals) {
  if (used >= size) {
    return;
  }
  int written = isfinite(value) ? snprintf(buffer + used, size - used, "%.*f", decimals, value)
                                : snprintf(buffer + used, size - used, "null");
  if (written > 0) {
    used += static_cast<size_t>(written);
  }
}

void appendText(char* buffer, size_t size, size_t& used, const char* text) {
  if (used >= size) {
    return;
  }
  int written = snprintf(buffer + used, size - used, "%s", text);
  if (written > 0) {
    used += static_cast<size_t>(written);
  }
}

}  // namespace

// ------------------------------------------------------------------ setup API

void Robot::begin(uint32_t baud) {
  if (begun_) {
    return;
  }
  begun_ = true;
  baud_ = baud;
#if !ARDUINO_USB_CDC_ON_BOOT
  Serial.setTxBufferSize(1024);   // telemetry is written without stalling the CAN polling
#endif
  Serial.begin(baud);
  if (baud <= 115200) {
    telemetryPeriodMs_ = 50;  // 20 Hz keeps a 115200 link well below its limit
  }
}

Joint& Robot::addJointInternal(const char* name, ODriveMotor* motor, Encoder* encoder) {
  if (started_) {
    log("ERROR: add joints in setup(), before the first robot.update()");
    return g_invalidJoint;
  }
  if (jointCount_ >= kMaxJoints) {
    configError_ = "too many joints (max 8)";
    return g_invalidJoint;
  }
  if (motor != nullptr) {
    if (bus_ == nullptr) {
      bus_ = &motor->bus();
    } else if (bus_ != &motor->bus()) {
      configError_ = "all ODrive motors must use the same CanBus";
    }
  }
  Joint& joint = joints_[jointCount_++];
  joint.setup(name, motor, encoder);
  return joint;
}

Joint& Robot::addJoint(const char* name, ODriveMotor& motor) {
  return addJointInternal(name, &motor, nullptr);
}

Joint& Robot::addJoint(const char* name, ODriveMotor& motor, Encoder& encoder) {
  return addJointInternal(name, &motor, &encoder);
}

Joint& Robot::addEncoder(const char* name, Encoder& encoder) {
  return addJointInternal(name, nullptr, &encoder);
}

Joint& Robot::addEncoder(Encoder& encoder) {
  char name[24];
  snprintf(name, sizeof(name), "joint_%d", jointCount_ + 1);
  return addJointInternal(name, nullptr, &encoder);
}

Joint& Robot::joint(int index) {
  if (index < 0 || index >= jointCount_) {
    return g_invalidJoint;
  }
  return joints_[index];
}

Joint* Robot::joint(const char* name) {
  for (int i = 0; i < jointCount_; i++) {
    if (strcmp(joints_[i].name(), name) == 0) {
      return &joints_[i];
    }
  }
  return nullptr;
}

void Robot::setTelemetryRate(float hz) {
  telemetryPeriodMs_ = hz > 0.0f ? static_cast<uint32_t>(1000.0f / constrain(hz, 1.0f, 200.0f)) : 0;
}

void Robot::enableAll() {
  for (int i = 0; i < jointCount_; i++) {
    joints_[i].enable();
  }
}

void Robot::disableAll() {
  for (int i = 0; i < jointCount_; i++) {
    joints_[i].disable();
  }
}

void Robot::log(const char* format, ...) {
  char text[200];
  va_list args;
  va_start(args, format);
  vsnprintf(text, sizeof(text), format, args);
  va_end(args);
  Serial.print("# ");
  Serial.println(text);
}

// ------------------------------------------------------------------ startup

bool Robot::loadWebConfig() {
  Preferences prefs;
  if (!prefs.begin(kPrefsNamespace, true)) {
    return false;
  }
  String stored = prefs.isKey(kPrefsKey) ? prefs.getString(kPrefsKey, "") : String();
  prefs.end();
  if (stored.length() == 0) {
    return false;
  }

  JsonDocument document;
  if (deserializeJson(document, stored)) {
    configError_ = "stored web configuration is corrupt; send it again from the studio";
    return false;
  }
  String error;
  if (!checkConfig(document.as<JsonObjectConst>(), error)) {
    configError_ = String("stored web configuration: ") + error;
    return false;
  }

  WebHardware hardware;
  buildHardware(document.as<JsonObjectConst>(), hardware);
  bus_ = hardware.bus;
  for (int i = 0; i < hardware.jointCount; i++) {
    WebJoint& item = hardware.joints[i];
    Joint& joint = addJointInternal(item.name, item.motor, item.encoder);
    joint.gearRatio(item.gear).reversed(item.direction < 0).offset(item.offset).limits(item.min, item.max).maxVelocity(item.maxVelocity);
  }
  webConfig_ = stored;
  return true;
}

void Robot::start() {
  if (started_) {
    return;
  }
  begin(baud_);
  startMs_ = millis();

  if (jointCount_ > 0) {
    source_ = ConfigSource::Sketch;
    if (configError_.length() == 0) {
      JsonDocument document;
      writeConfig(document.to<JsonObject>(), joints_, jointCount_, bus_, "");
      String error;
      if (!checkConfig(document.as<JsonObjectConst>(), error)) {
        configError_ = error;
      }
    }
  } else if (loadWebConfig()) {
    source_ = ConfigSource::Web;
  }
  started_ = true;

  if (configError_.length() > 0) {
    log("ERROR: %s", configError_.c_str());
    log("Hardware not started. Fix the configuration and upload/send it again.");
  } else {
    startHardware();
  }
  if (source_ == ConfigSource::None) {
    log("DCLabRobot %s ready. No hardware yet: configure it in DC_LAB Studio > Hardware control.", DCLAB_ROBOT_VERSION);
  }
  sendHello(-1);
}

void Robot::startHardware() {
  hardwareOk_ = true;
  if (bus_ != nullptr && !bus_->begin()) {
    log("ERROR: CAN bus: %s", bus_->lastError());
    hardwareOk_ = false;
  }
  for (int i = 0; i < jointCount_; i++) {
    Joint& joint = joints_[i];
    if (joint.motor() != nullptr) {
      joint.motor()->begin();
    }
    if (joint.hasExternalEncoder() && !joint.encoder()->begin()) {
      log("WARNING: %s: %s", joint.name(), joint.encoder()->lastError());
    }
  }
}

// ------------------------------------------------------------------ main loop

void Robot::update() {
  if (!started_) {
    start();
  }
  uint32_t now = millis();

  readSerial();
  if (bus_ != nullptr && hardwareOk_) {
    bus_->poll();
  }
  for (int i = 0; i < jointCount_; i++) {
    if (joints_[i].hasExternalEncoder()) {
      joints_[i].encoder()->update();
    }
  }
  if (hardwareOk_) {
    serviceMotors(now);
  }

  if (telemetryPeriodMs_ > 0 && jointCount_ > 0 && now - lastTelemetryMs_ >= telemetryPeriodMs_) {
    lastTelemetryMs_ = now;
    sendTelemetry();
  }
  if (now - lastStatusMs_ >= kStatusPeriodMs) {
    lastStatusMs_ = now;
    sendStatus();
  }
  checkFaults(now);
  checkWatchdog(now);
}

void Robot::serviceMotors(uint32_t now) {
  if (bus_ == nullptr) {
    return;
  }
  bool feedback = now - lastFeedbackMs_ >= kFeedbackPeriodMs;
  bool vbus = now - lastVbusMs_ >= kVbusPeriodMs;
  if (feedback) {
    lastFeedbackMs_ = now;
  }
  if (vbus) {
    lastVbusMs_ = now;
  }
  for (int i = 0; i < jointCount_; i++) {
    ODriveMotor* motor = joints_[i].motor();
    if (motor == nullptr) {
      continue;
    }
    if (feedback) {
      motor->requestFeedback();
    }
    if (vbus) {
      motor->requestBusVoltage();
    }
  }
}

void Robot::checkFaults(uint32_t now) {
  if (!hardwareOk_ || now - startMs_ < kFaultGraceMs) {
    return;
  }
  for (int i = 0; i < jointCount_; i++) {
    Joint& joint = joints_[i];
    uint8_t code = kNoFault;
    if (joint.motor() != nullptr && !joint.motor()->online()) {
      code = kDriverOffline;
    } else if (joint.motor() != nullptr && joint.motor()->axisError() != 0) {
      code = kDriverError;
    } else if (joint.hasExternalEncoder() && !joint.encoder()->healthy()) {
      code = kEncoderFault;
    }
    if (code != kNoFault && code != lastFault_[i]) {
      char text[120];
      if (code == kDriverOffline) {
        snprintf(text, sizeof(text), "ODrive node %u not answering on CAN", joint.motor()->nodeId());
        sendFault(i, "DRIVER_OFFLINE", text);
      } else if (code == kDriverError) {
        snprintf(text, sizeof(text), "ODrive node %u axis error 0x%08lX", joint.motor()->nodeId(),
                 static_cast<unsigned long>(joint.motor()->axisError()));
        sendFault(i, "DRIVER_ERROR", text);
      } else {
        sendFault(i, "ENCODER", joint.encoder()->lastError());
      }
    }
    lastFault_[i] = code;
  }
}

void Robot::checkWatchdog(uint32_t now) {
  if (!hostEnabled_ || now - lastHostMs_ < kWatchdogMs) {
    return;
  }
  hostEnabled_ = false;
  disableAll();
  sendFault(-1, "WATCHDOG", "No message from the studio for 500 ms: all motors set to idle");
}

// ------------------------------------------------------------------ incoming

void Robot::readSerial() {
  int budget = 512;
  while (budget-- > 0 && Serial.available() > 0) {
    char c = static_cast<char>(Serial.read());
    if (c == '\n') {
      if (!lineOverflow_ && lineLength_ > 0) {
        line_[lineLength_] = '\0';
        handleLine(line_, lineLength_);
      }
      lineLength_ = 0;
      lineOverflow_ = false;
    } else if (c != '\r') {
      if (lineLength_ < sizeof(line_) - 1) {
        line_[lineLength_++] = c;
      } else {
        lineOverflow_ = true;
      }
    }
  }
}

void Robot::handleLine(char* line, size_t length) {
  if (line[0] != '{') {
    return;
  }
  char* star = strrchr(line, '*');
  if (star != nullptr && strlen(star + 1) == 4) {
    size_t payloadLength = static_cast<size_t>(star - line);
    uint16_t expected = static_cast<uint16_t>(strtoul(star + 1, nullptr, 16));
    if (crc16(line, payloadLength) != expected) {
      badFrames_++;
      return;
    }
    *star = '\0';
    length = payloadLength;
  }

  JsonDocument message;
  if (deserializeJson(message, line, length)) {
    badFrames_++;
    return;
  }
  lastHostMs_ = millis();
  const char* type = message["t"] | "";
  int seq = message["s"] | -1;
  handleMessage(type, seq, message);
}

int Robot::jointIndexFrom(JsonDocument& message, int seq, bool allowAll, bool& all) {
  all = message["j"].isNull();
  if (all) {
    if (!allowAll) {
      sendNack(seq, "BAD_JOINT", "joint index 'j' is required");
      return -1;
    }
    return 0;
  }
  int index = message["j"] | -1;
  if (index < 0 || index >= jointCount_) {
    sendNack(seq, "BAD_JOINT", "no joint with that index");
    return -1;
  }
  return index;
}

void Robot::handleMessage(const char* type, int seq, JsonDocument& message) {
  bool all = false;

  if (strcmp(type, "HB") == 0) {
    return;
  }
  if (strcmp(type, "HELLO") == 0) {
    sendHello(seq);
    return;
  }
  if (strcmp(type, "GET_CONFIG") == 0) {
    sendConfig(seq);
    return;
  }
  if (strcmp(type, "SET_CONFIG") == 0) {
    if (source_ == ConfigSource::Sketch) {
      sendNack(seq, "SKETCH_CONFIG",
               "This sketch declares its hardware in code. Upload the DCLabRobot 'WebConfigured' example to configure it from the website.");
      return;
    }
    JsonObjectConst config = message["cfg"].as<JsonObjectConst>();
    String error;
    if (config.isNull() || !checkConfig(config, error)) {
      sendNack(seq, "CONFIG", config.isNull() ? "missing 'cfg'" : error.c_str());
      return;
    }
    String serialized;
    serializeJson(config, serialized);
    Preferences prefs;
    bool saved = prefs.begin(kPrefsNamespace, false) && prefs.putString(kPrefsKey, serialized) == serialized.length();
    prefs.end();
    if (!saved) {
      sendNack(seq, "STORAGE", "could not save the configuration to flash");
      return;
    }
    disableAll();
    sendAck(seq);
    log("Configuration saved. Restarting to apply it...");
    restartSoon();
    return;
  }
  if (strcmp(type, "CLEAR_CONFIG") == 0) {
    Preferences prefs;
    if (prefs.begin(kPrefsNamespace, false)) {
      prefs.remove(kPrefsKey);
      prefs.end();
    }
    disableAll();
    sendAck(seq);
    log("Web configuration erased. Restarting...");
    restartSoon();
    return;
  }
  if (strcmp(type, "TEL_RATE") == 0) {
    setTelemetryRate(message["hz"] | 20.0f);
    sendAck(seq);
    return;
  }
  if (strcmp(type, "SCAN") == 0) {
    sendScan(seq);
    return;
  }

  if (strcmp(type, "ENABLE") == 0) {
    int index = jointIndexFrom(message, seq, true, all);
    if (index < 0) {
      return;
    }
    if (!hardwareOk_) {
      sendNack(seq, "NOT_READY", configError_.length() ? configError_.c_str() : "hardware not started");
      return;
    }
    bool any = false;
    for (int i = 0; i < jointCount_; i++) {
      if ((all || i == index) && joints_[i].enable()) {
        any = true;
      }
    }
    if (!any) {
      sendNack(seq, "NO_MOTOR", "that joint has no motor");
      return;
    }
    hostEnabled_ = true;
    sendAck(seq);
    return;
  }
  if (strcmp(type, "DISABLE") == 0 || strcmp(type, "STOP") == 0) {
    int index = strcmp(type, "STOP") == 0 ? 0 : jointIndexFrom(message, seq, true, all);
    if (strcmp(type, "STOP") == 0) {
      all = true;
    }
    if (index < 0) {
      return;
    }
    for (int i = 0; i < jointCount_; i++) {
      if (all || i == index) {
        joints_[i].disable();
      }
    }
    if (all) {
      hostEnabled_ = false;
    }
    sendAck(seq);
    return;
  }
  if (strcmp(type, "CLEAR_FAULT") == 0) {
    int index = jointIndexFrom(message, seq, true, all);
    if (index < 0) {
      return;
    }
    for (int i = 0; i < jointCount_; i++) {
      if (all || i == index) {
        joints_[i].clearErrors();
        lastFault_[i] = kNoFault;
      }
    }
    sendAck(seq);
    return;
  }
  if (strcmp(type, "ZERO") == 0) {
    int index = jointIndexFrom(message, seq, false, all);
    if (index < 0) {
      return;
    }
    joints_[index].zeroHere();
    JsonDocument reply;
    reply["t"] = "ACK";
    reply["re"] = seq;
    reply["offset"] = joints_[index].offsetRad();
    sendDocument(reply);
    return;
  }
  if (strcmp(type, "POS") == 0 || strcmp(type, "VEL") == 0) {
    int index = jointIndexFrom(message, seq, false, all);
    if (index < 0) {
      return;
    }
    Joint& joint = joints_[index];
    float value = message["v"] | NAN;
    bool wantAck = message["a"] | true;
    if (!joint.hasMotor()) {
      sendNack(seq, "NO_MOTOR", "that joint has no motor");
      return;
    }
    if (!isfinite(value)) {
      sendNack(seq, "BAD_VALUE", "'v' must be a number");
      return;
    }
    if (!joint.enabled()) {
      sendNack(seq, "NOT_ENABLED", "enable the joint first");
      return;
    }
    bool ok = strcmp(type, "POS") == 0 ? joint.setPosition(value) : joint.setVelocity(value);
    if (!ok) {
      sendNack(seq, "BAD_VALUE", "command rejected");
    } else if (wantAck) {
      sendAck(seq);
    }
    return;
  }

  sendNack(seq, "UNKNOWN", "unknown message type");
}

// ------------------------------------------------------------------ outgoing

void Robot::sendDocument(JsonDocument& document) {
  size_t length = serializeJson(document, g_frame, sizeof(g_frame));
  if (length == 0 || length >= sizeof(g_frame) - 1) {
    log("ERROR: message too large to send");
    return;
  }
  writeFrame(Serial, g_frame, length);
}

void Robot::sendAck(int seq) {
  JsonDocument reply;
  reply["t"] = "ACK";
  reply["re"] = seq;
  sendDocument(reply);
}

void Robot::sendNack(int seq, const char* code, const char* text) {
  JsonDocument reply;
  reply["t"] = "NACK";
  reply["re"] = seq;
  reply["code"] = code;
  reply["msg"] = text;
  sendDocument(reply);
}

void Robot::sendFault(int jointIndex, const char* code, const char* text) {
  JsonDocument fault;
  fault["t"] = "FAULT";
  if (jointIndex >= 0) {
    fault["j"] = jointIndex;
  }
  fault["code"] = code;
  fault["msg"] = text;
  sendDocument(fault);
}

void Robot::sendHello(int seq) {
  JsonDocument hello;
  hello["t"] = "HELLO";
  if (seq >= 0) {
    hello["re"] = seq;
  }
  hello["lib"] = "DCLabRobot";
  hello["ver"] = DCLAB_ROBOT_VERSION;
  hello["proto"] = DCLAB_PROTOCOL_VERSION;
  hello["chip"] = chipName();
  hello["src"] = source_ == ConfigSource::Sketch ? "sketch" : source_ == ConfigSource::Web ? "web" : "none";
  hello["ok"] = hardwareOk_;
  hello["tel_ms"] = telemetryPeriodMs_;
  if (configError_.length() > 0) {
    hello["err"] = configError_;
  }
  JsonArray names = hello["joints"].to<JsonArray>();
  for (int i = 0; i < jointCount_; i++) {
    names.add(joints_[i].name());
  }
  sendDocument(hello);
}

void Robot::sendConfig(int seq) {
  JsonDocument reply;
  reply["t"] = "CONFIG";
  if (seq >= 0) {
    reply["re"] = seq;
  }
  reply["src"] = source_ == ConfigSource::Sketch ? "sketch" : source_ == ConfigSource::Web ? "web" : "none";
  if (source_ == ConfigSource::Web) {
    JsonDocument stored;
    if (!deserializeJson(stored, webConfig_)) {
      reply["cfg"] = stored;
    }
  } else if (source_ == ConfigSource::Sketch) {
    writeConfig(reply["cfg"].to<JsonObject>(), joints_, jointCount_, bus_, "");
  }
  sendDocument(reply);
}

void Robot::sendStatus() {
  JsonDocument status;
  status["t"] = "STATUS";
  status["up"] = millis();
  status["en"] = hostEnabled_;
  status["ok"] = hardwareOk_;
  status["bad"] = badFrames_;
  if (bus_ != nullptr) {
    JsonObject can = status["can"].to<JsonObject>();
    can["st"] = bus_->stateName();
    can["tx"] = bus_->framesSent();
    can["rx"] = bus_->framesReceived();
    can["drop"] = bus_->framesDropped();
    can["txe"] = bus_->txErrorCounter();
    can["rxe"] = bus_->rxErrorCounter();
    can["boff"] = bus_->busOffCount();
  }
  JsonArray vbus = status["vbus"].to<JsonArray>();
  for (int i = 0; i < jointCount_; i++) {
    ODriveMotor* motor = joints_[i].motor();
    if (motor != nullptr && motor->online()) {
      vbus.add(roundf(motor->busVoltage() * 10.0f) / 10.0f);
    } else {
      vbus.add(nullptr);
    }
  }
  sendDocument(status);
}

// {"t":"TEL","ms":123,"j":[[pos,vel,state,error,flags],...]}
// flags: 1 online, 2 enabled, 4 has motor, 8 fault
void Robot::sendTelemetry() {
  size_t used = 0;
  int written = snprintf(g_frame, sizeof(g_frame), "{\"t\":\"TEL\",\"ms\":%lu,\"j\":[", static_cast<unsigned long>(millis()));
  used = written > 0 ? static_cast<size_t>(written) : 0;
  for (int i = 0; i < jointCount_; i++) {
    Joint& joint = joints_[i];
    ODriveMotor* motor = joint.motor();
    uint8_t flags = (joint.online() ? 1 : 0) | (joint.enabled() ? 2 : 0) | (motor ? 4 : 0) | (joint.faulted() ? 8 : 0);
    appendText(g_frame, sizeof(g_frame), used, i == 0 ? "[" : ",[");
    appendNumber(g_frame, sizeof(g_frame), used, joint.position(), 4);
    appendText(g_frame, sizeof(g_frame), used, ",");
    appendNumber(g_frame, sizeof(g_frame), used, joint.velocity(), 3);
    char tail[48];
    snprintf(tail, sizeof(tail), ",%d,%lu,%u]", motor ? motor->state() : -1,
             static_cast<unsigned long>(motor ? motor->axisError() : 0), flags);
    appendText(g_frame, sizeof(g_frame), used, tail);
  }
  appendText(g_frame, sizeof(g_frame), used, "]}");
  if (used < sizeof(g_frame)) {
    writeFrame(Serial, g_frame, used);
  }
}

void Robot::sendScan(int seq) {
  JsonDocument reply;
  reply["t"] = "SCAN";
  reply["re"] = seq;
  if (bus_ == nullptr || !hardwareOk_) {
    reply["can"] = false;
    reply["msg"] = "CAN bus is not configured or not started";
  } else {
    reply["can"] = true;
    uint32_t now = millis();
    JsonArray nodes = reply["nodes"].to<JsonArray>();
    for (uint8_t node = 0; node < 64; node++) {
      uint32_t seen = bus_->nodeLastSeenMs(node);
      if (seen != 0 && now - seen < 1000) {
        JsonObject item = nodes.add<JsonObject>();
        item["id"] = node;
        item["st"] = bus_->nodeState(node);
        item["err"] = bus_->nodeError(node);
      }
    }
  }
  sendDocument(reply);
}

void Robot::restartSoon() {
  Serial.flush();
  delay(300);
  ESP.restart();
}

}  // namespace dclab
