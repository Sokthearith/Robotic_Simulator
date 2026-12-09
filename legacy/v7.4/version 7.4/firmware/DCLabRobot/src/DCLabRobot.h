// DCLabRobot - connect encoders and ODrive CAN motors to DC_LAB Robotic Studio.
//
// Option A: configure everything on the website (Hardware control section):
//
//   #include <DCLabRobot.h>
//   void setup() { robot.begin(); }
//   void loop()  { robot.update(); }
//
// Option B: declare the hardware in the sketch.
//
// B1 - motors driven by the ESP32 itself (no CAN): Step/Dir stepper or DC motor + encoders,
//      the PID runs on the ESP32:
//
//   #include <DCLabRobot.h>
//   Encoder motorEnc = Encoder::as5047(15);                       // on the motor shaft
//   Encoder jointEnc = Encoder::as5600();                         // on the joint output (optional)
//   LocalMotor arm = LocalMotor::stepDir(25, 26, 27, 3200);       // STEP, DIR, EN, steps/rev
//
//   void setup() {
//     robot.begin(921600);
//     arm.encoder(motorEnc).pid(20, 0, 0);
//     robot.addJoint("arm", arm, jointEnc).gearRatio(5).limitsDegrees(-90, 90);
//   }
//   void loop() { robot.update(); }
//
// B2 - ODrive / MKS ODrive Mini motors on CAN:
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

#include "DCLabActuator.h"
#include "DCLabCan.h"
#include "DCLabEncoder.h"
#include "DCLabJoint.h"
#include "DCLabLocalMotor.h"
#include "DCLabODrive.h"
#include "DCLabPid.h"
#include "DCLabPins.h"

#define DCLAB_ROBOT_VERSION "0.4.0"
#define DCLAB_PROTOCOL_VERSION 2

namespace dclab {

enum class ConfigSource : uint8_t {
  None,
  Sketch,
  Web,
};

class Robot {
 public:
  void begin(uint32_t baud = 115200);

  Joint& addJoint(const char* name, Actuator& motor);                    // ODriveMotor or LocalMotor
  Joint& addJoint(const char* name, Actuator& motor, Encoder& encoder);  // + encoder on the joint output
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
  Joint& addJointInternal(const char* name, Actuator* motor, Encoder* encoder);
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
  void sendGains(int seq, int jointIndex);
  void handleSetGains(int seq, JsonDocument& message);
  bool saveWebGains(int jointIndex);
  void handleTestDirection(int seq, JsonDocument& message);
  void serviceDirectionTests();
  void handleSetCalibration(int seq, JsonDocument& message);
  bool saveWebCalibration(int jointIndex);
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
  uint32_t telemetryDropped_ = 0;

  uint32_t telemetryPeriodMs_ = 50;
  uint32_t lastTelemetryMs_ = 0;
  uint32_t lastFeedbackMs_ = 0;
  uint32_t lastVbusMs_ = 0;
  uint32_t lastStatusMs_ = 0;
  uint32_t lastHostMs_ = 0;
  bool hostEnabled_ = false;
  uint8_t lastFault_[kMaxJoints] = {};
  const char* lastLocalFault_[kMaxJoints] = {};

  // calibration direction tests waiting for their result (reply is sent when the move ends)
  bool dirTestPending_[kMaxJoints] = {};
  int dirTestSeq_[kMaxJoints] = {};
  float dirTestJointStart_[kMaxJoints] = {};
};

}  // namespace dclab

extern dclab::Robot robot;

#ifndef DCLAB_NO_USING_NAMESPACE
using namespace dclab;
#endif
