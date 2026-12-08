// DCLabRobot - connect encoders and ODrive CAN motors to DC_LAB Robotic Studio.
//
// Option A: configure everything on the website (Hardware control section):
//
//   #include <DCLabRobot.h>
//   void setup() { robot.begin(); }
//   void loop()  { robot.update(); }
//
// Option B: declare the hardware in the sketch:
//
//   #include <DCLabRobot.h>
//   CanBus can(5, 4, 500000);                          // ESP32 built-in CAN + transceiver
//   // or: CanBus can = CanBus::mcp2515(5, 250000, 8000000);  // MCP2515 SPI module (CS, bit/s, crystal)
//   ODriveMotor base(can, 0);
//   Encoder wrist = Encoder::as5600();
//
//   void setup() {
//     robot.begin();
//     robot.addJoint("base", base).gearRatio(10);
//     robot.addEncoder("wrist", wrist);
//   }
//   void loop() {
//     robot.update();          // streams positions to the studio, runs its commands
//   }
#pragma once

#if !defined(ARDUINO_ARCH_ESP32)
#error "DCLabRobot supports the ESP32 family (ESP32, ESP32-S3, ESP32-C3). Select an ESP32 board in Tools > Board."
#endif

#include <Arduino.h>
#include <ArduinoJson.h>

#include "DCLabCan.h"
#include "DCLabEncoder.h"
#include "DCLabJoint.h"
#include "DCLabODrive.h"
#include "DCLabPins.h"

#define DCLAB_ROBOT_VERSION "0.2.0"
#define DCLAB_PROTOCOL_VERSION 1

namespace dclab {

enum class ConfigSource : uint8_t {
  None,
  Sketch,
  Web,
};

class Robot {
 public:
  void begin(uint32_t baud = 115200);

  Joint& addJoint(const char* name, ODriveMotor& motor);
  Joint& addJoint(const char* name, ODriveMotor& motor, Encoder& encoder);
  Joint& addEncoder(const char* name, Encoder& encoder);
  Joint& addEncoder(Encoder& encoder);  // named joint_1, joint_2, ...

  void update();  // call every loop(), avoid long delay()

  int jointCount() const { return jointCount_; }
  Joint& joint(int index);
  Joint* joint(const char* name);

  void setTelemetryRate(float hz);  // default 20 Hz, 0 = off
  void enableAll();
  void disableAll();

  ConfigSource configSource() const { return source_; }
  const char* configError() const { return configError_.c_str(); }
  void log(const char* format, ...);  // prints "# ..." (shown in the studio log)

 private:
  Joint& addJointInternal(const char* name, ODriveMotor* motor, Encoder* encoder);
  void start();
  void startHardware();
  bool loadWebConfig();
  void readSerial();
  void handleLine(char* line, size_t length);
  void handleMessage(const char* type, int seq, JsonDocument& message);
  void serviceMotors(uint32_t now);
  void checkFaults(uint32_t now);
  void checkWatchdog(uint32_t now);

  void sendDocument(JsonDocument& document);
  void sendAck(int seq);
  void sendNack(int seq, const char* code, const char* text);
  void sendFault(int jointIndex, const char* code, const char* text);
  void sendHello(int seq);
  void sendConfig(int seq);
  void sendStatus();
  void sendTelemetry();
  void sendScan(int seq);
  void restartSoon();

  int jointIndexFrom(JsonDocument& message, int seq, bool allowAll, bool& all);

  Joint joints_[kMaxJoints];
  int jointCount_ = 0;
  CanBus* bus_ = nullptr;
  ConfigSource source_ = ConfigSource::None;
  String webConfig_;
  String configError_;

  bool begun_ = false;
  bool started_ = false;
  bool hardwareOk_ = false;
  uint32_t baud_ = 115200;
  uint32_t startMs_ = 0;

  char line_[2048];
  size_t lineLength_ = 0;
  bool lineOverflow_ = false;
  uint32_t badFrames_ = 0;

  uint32_t telemetryPeriodMs_ = 50;
  uint32_t lastTelemetryMs_ = 0;
  uint32_t lastFeedbackMs_ = 0;
  uint32_t lastVbusMs_ = 0;
  uint32_t lastStatusMs_ = 0;
  uint32_t lastHostMs_ = 0;
  bool hostEnabled_ = false;
  uint8_t lastFault_[kMaxJoints] = {};
};

}  // namespace dclab

extern dclab::Robot robot;

#ifndef DCLAB_NO_USING_NAMESPACE
using namespace dclab;
#endif
