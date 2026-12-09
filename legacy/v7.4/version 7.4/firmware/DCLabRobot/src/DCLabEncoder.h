// Encoders: AB quadrature (interrupts), AS5047 (SPI, 14 bit), AS5600 (I2C, 12 bit).
//
//   Encoder joint1 = Encoder::quadrature(32, 33, 4000);  // A pin, B pin, counts per revolution
//   Encoder joint2 = Encoder::as5047(5);                  // SPI chip-select pin
//   Encoder joint3 = Encoder::as5600();                   // I2C (one per bus, address 0x36)
//
// read() returns the multi-turn shaft angle in radians, velocity() in rad/s.
// countsPerRev for quadrature = 4 x encoder lines (PPR).
#pragma once

#include <Arduino.h>

namespace dclab {

enum class EncoderType : uint8_t {
  None = 0,
  Quadrature,
  AS5047,
  AS5600,
};

class Encoder {
 public:
  Encoder() = default;

  static Encoder quadrature(int pinA, int pinB, uint32_t countsPerRev);
  static Encoder as5047(int chipSelectPin);
  static Encoder as5600();

  // Shared bus pins. -1 keeps the board default (SCK/MISO/MOSI, SDA/SCL).
  static void setSpiPins(int sck, int miso, int mosi);
  static void setI2cPins(int sda, int scl);
  static int spiSck();
  static int spiMiso();
  static int spiMosi();
  static int i2cSda();
  static int i2cScl();
  static void beginSpiBus();   // starts the shared SPI bus once (AS5047 encoders, MCP2515 CAN module)

  Encoder& reversed(bool on = true);

  bool begin();    // called by robot.update(); call it yourself when used without the robot
  void update();   // samples absolute encoders and computes velocity; call often

  float read() const;          // rad, multi-turn, after zero and direction
  float readDegrees() const;
  float velocity() const;      // rad/s
  void setZero(float currentAngle = 0.0f);
  Encoder& setZeroOffset(float shaftRad);   // stored zero from the studio calibration (rad, shaft frame)
  float zeroOffset() const { return zero_; }
  bool isAbsolute() const { return type_ == EncoderType::AS5047 || type_ == EncoderType::AS5600; }
  bool hasReading() const;                  // false until an absolute encoder answered once

  bool healthy() const { return healthy_; }
  const char* lastError() const { return error_; }
  EncoderType type() const { return type_; }
  const char* typeName() const;
  bool isReversed() const { return reversed_; }
  int pinA() const { return pinA_; }
  int pinB() const { return pinB_; }
  int chipSelectPin() const { return chipSelect_; }
  uint32_t countsPerRev() const { return countsPerRev_; }

 private:
  static void quadratureIsr(void* arg);
  float shaftAngle() const;
  bool readAs5047(uint16_t& counts);
  bool readAs5600(uint16_t& counts);
  void checkAs5600Magnet();
  void sampleAbsolute();

  EncoderType type_ = EncoderType::None;
  int pinA_ = -1;
  int pinB_ = -1;
  int chipSelect_ = -1;
  uint32_t countsPerRev_ = 0;
  bool reversed_ = false;
  bool started_ = false;
  bool healthy_ = false;
  const char* error_ = "not started";

  volatile int32_t count_ = 0;
  volatile uint8_t abState_ = 0;

  int32_t lastRaw_ = -1;
  int32_t turns_ = 0;
  uint8_t badReads_ = 0;
  bool magnetOk_ = true;
  uint32_t lastSampleUs_ = 0;
  uint32_t lastMagnetMs_ = 0;

  float zero_ = 0.0f;
  float velocity_ = 0.0f;
  float lastVelocityAngle_ = 0.0f;
  uint32_t lastVelocityUs_ = 0;
};

}  // namespace dclab
