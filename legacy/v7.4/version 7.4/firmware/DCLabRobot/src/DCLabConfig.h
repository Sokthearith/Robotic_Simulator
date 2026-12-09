// Hardware configuration as JSON (the same format the studio website sends):
//
// {"v":2,"board":"esp32",
//  "can":{"type":"twai","tx":5,"rx":4,"bitrate":500000,"xcvr":"SN65HVD230"},
//     or {"type":"mcp2515","cs":5,"xtal":8,"bitrate":250000}  (MCP2515 module on the SPI bus below)
//  "spi":{"sck":18,"miso":19,"mosi":23},
//  "i2c":{"sda":21,"scl":22},
//  "joints":[
//    {"name":"base","drv":{"type":"odrive_can","node":0},"enc":{"type":"driver"},
//     "gear":10,"dir":1,"offset":0,"min":-3.14,"max":3.14,"vmax":6.28,"amax":20},
//    {"name":"arm","drv":{"type":"stepdir","step":25,"dir":26,"en":27,"spr":3200},
//     "menc":{"type":"as5047","cs":15},"enc":{"type":"as5600"},
//     "pid":{"kp":20,"ki":0,"kd":0,"kff":1},"fb":"motor","gear":5,"ferr":0.5},
//    {"name":"wrist","drv":{"type":"dc","mode":"pwm_dir","pwm":32,"dir":33},
//     "menc":{"type":"quadrature","a":34,"b":35,"cpr":2400},"enc":{"type":"driver"},"gear":30}]}
//
// drv.type:  "odrive_can" {node}               ODrive / MKS ODrive Mini on CAN (no ESP32 PID)
//            "stepdir" {step,dir,en?,spr,en_hi?,rev?,max_sps?}   stepper driver on ESP32 pins
//            "dc" {mode:"pwm_dir",pwm,dir,en?} | {mode:"in_in",in1,in2}, hz?, rev?   DC motor H-bridge
//            "servo" {pin,min_us?,max_us?,range?,rev?}   RC servo signal (v0.4; servo powered separately)
//            "none"                             encoder-only joint
// menc:      encoder on the MOTOR shaft of a stepdir/dc motor (quadrature/as5047/as5600/none).
//            With it the ESP32 runs a PID loop; a stepper without it runs open loop.
// enc.type:  "driver" (no separate joint encoder: the joint follows the motor) |
//            "quadrature" {a,b,cpr} | "as5047" {cs} | "as5600" | "none";  optional "rev": true
// pid:       {kp,ki,kd,kff,imax,omax}   local motors only
// fb:        "motor" (default) | "joint": which encoder the local PID follows
// vmax, amax: joint rad/s and rad/s^2;  ferr: following-error fault threshold, joint rad (local motors)
// offset:    joint rad (motor side zero);  enc.zero: stored joint-encoder zero (rad, shaft frame)
// home:      power-on pose, joint rad (joints without an absolute joint encoder)  - written by the
//            studio's calibration wizard (0.3.1)
#pragma once

#include <Arduino.h>
#include <ArduinoJson.h>

#include "DCLabCan.h"
#include "DCLabEncoder.h"
#include "DCLabJoint.h"
#include "DCLabLocalMotor.h"
#include "DCLabODrive.h"

namespace dclab {

struct WebJoint {
  char name[16] = "";
  Actuator* motor = nullptr;
  Encoder* encoder = nullptr;
  float gear = 1.0f;
  float direction = 1.0f;
  float offset = 0.0f;
  float min = 0.0f;
  float max = 0.0f;
  float maxVelocity = 0.0f;
  float maxAcceleration = 0.0f;
  float followingError = 0.0f;
  float home = NAN;
  Feedback feedback = Feedback::Motor;
};

struct WebHardware {
  CanBus* bus = nullptr;
  WebJoint joints[kMaxJoints];
  int jointCount = 0;
};

// Checks names, driver/encoder types, CAN node ids, gains and every pin (valid, not reserved, not used twice).
bool checkConfig(JsonObjectConst config, String& error);

// Creates the objects for a configuration that passed checkConfig().
void buildHardware(JsonObjectConst config, WebHardware& hardware);

// Describes hardware declared in a sketch in the same JSON format.
void writeConfig(JsonObject config, const Joint* joints, int count, const CanBus* bus, const char* transceiver);

}  // namespace dclab
