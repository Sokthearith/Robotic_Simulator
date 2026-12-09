#include "DCLabEncoder.h"

#include <SPI.h>
#include <Wire.h>

#include "hal/gpio_ll.h"
#include "soc/gpio_struct.h"

namespace dclab {

namespace {

constexpr float kTwoPi = 6.28318530718f;
constexpr uint8_t kAs5600Address = 0x36;
constexpr uint32_t kAbsoluteSamplePeriodUs = 500;
constexpr uint32_t kVelocityPeriodUs = 5000;
constexpr float kVelocityFilter = 0.3f;

// In DRAM so the interrupt also works while flash is busy (e.g. saving settings).
DRAM_ATTR const int8_t kQuadratureTable[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

int g_spiSck = -1;
int g_spiMiso = -1;
int g_spiMosi = -1;
bool g_spiStarted = false;

int g_i2cSda = -1;
int g_i2cScl = -1;
bool g_i2cStarted = false;

}  // namespace

Encoder Encoder::quadrature(int pinA, int pinB, uint32_t countsPerRev) {
  Encoder encoder;
  encoder.type_ = EncoderType::Quadrature;
  encoder.pinA_ = pinA;
  encoder.pinB_ = pinB;
  encoder.countsPerRev_ = countsPerRev;
  return encoder;
}

Encoder Encoder::as5047(int chipSelectPin) {
  Encoder encoder;
  encoder.type_ = EncoderType::AS5047;
  encoder.chipSelect_ = chipSelectPin;
  encoder.countsPerRev_ = 16384;
  return encoder;
}

Encoder Encoder::as5600() {
  Encoder encoder;
  encoder.type_ = EncoderType::AS5600;
  encoder.countsPerRev_ = 4096;
  return encoder;
}

void Encoder::setSpiPins(int sck, int miso, int mosi) {
  g_spiSck = sck;
  g_spiMiso = miso;
  g_spiMosi = mosi;
}

void Encoder::setI2cPins(int sda, int scl) {
  g_i2cSda = sda;
  g_i2cScl = scl;
}

int Encoder::spiSck() {
  return g_spiSck >= 0 ? g_spiSck : SCK;
}

int Encoder::spiMiso() {
  return g_spiMiso >= 0 ? g_spiMiso : MISO;
}

int Encoder::spiMosi() {
  return g_spiMosi >= 0 ? g_spiMosi : MOSI;
}

int Encoder::i2cSda() {
  return g_i2cSda >= 0 ? g_i2cSda : SDA;
}

int Encoder::i2cScl() {
  return g_i2cScl >= 0 ? g_i2cScl : SCL;
}

void Encoder::beginSpiBus() {
  if (!g_spiStarted) {
    SPI.begin(spiSck(), spiMiso(), spiMosi(), -1);
    g_spiStarted = true;
  }
}

Encoder& Encoder::reversed(bool on) {
  reversed_ = on;
  return *this;
}

const char* Encoder::typeName() const {
  switch (type_) {
    case EncoderType::Quadrature:
      return "quadrature";
    case EncoderType::AS5047:
      return "as5047";
    case EncoderType::AS5600:
      return "as5600";
    default:
      return "none";
  }
}

void IRAM_ATTR Encoder::quadratureIsr(void* arg) {
  Encoder* encoder = static_cast<Encoder*>(arg);
  uint8_t state = static_cast<uint8_t>((gpio_ll_get_level(&GPIO, static_cast<gpio_num_t>(encoder->pinA_)) << 1) |
                                       gpio_ll_get_level(&GPIO, static_cast<gpio_num_t>(encoder->pinB_)));
  encoder->count_ += kQuadratureTable[(encoder->abState_ << 2) | state];
  encoder->abState_ = state;
}

bool Encoder::begin() {
  if (started_) {
    return healthy_;
  }
  started_ = true;

  switch (type_) {
    case EncoderType::Quadrature: {
      if (countsPerRev_ == 0) {
        error_ = "counts per revolution is 0";
        return false;
      }
      pinMode(pinA_, INPUT_PULLUP);
      pinMode(pinB_, INPUT_PULLUP);
      abState_ = static_cast<uint8_t>((digitalRead(pinA_) << 1) | digitalRead(pinB_));
      attachInterruptArg(digitalPinToInterrupt(pinA_), quadratureIsr, this, CHANGE);
      attachInterruptArg(digitalPinToInterrupt(pinB_), quadratureIsr, this, CHANGE);
      healthy_ = true;
      error_ = "";
      break;
    }
    case EncoderType::AS5047: {
      beginSpiBus();
      pinMode(chipSelect_, OUTPUT);
      digitalWrite(chipSelect_, HIGH);
      uint16_t counts = 0;
      readAs5047(counts);  // first frame only primes the pipeline
      delayMicroseconds(5);
      healthy_ = readAs5047(counts);
      error_ = healthy_ ? "" : "AS5047 not answering (check SPI wiring and CS pin)";
      if (healthy_) {
        lastRaw_ = counts;
      }
      break;
    }
    case EncoderType::AS5600: {
      if (!g_i2cStarted) {
        Wire.begin(i2cSda(), i2cScl());
        Wire.setClock(400000);
        g_i2cStarted = true;
      }
      uint16_t counts = 0;
      healthy_ = readAs5600(counts);
      error_ = healthy_ ? "" : "AS5600 not found at I2C address 0x36";
      if (healthy_) {
        lastRaw_ = counts;
        checkAs5600Magnet();
      }
      break;
    }
    default:
      error_ = "no encoder type";
      return false;
  }
  lastVelocityUs_ = micros();
  lastVelocityAngle_ = shaftAngle();
  return healthy_;
}

bool Encoder::readAs5047(uint16_t& counts) {
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE1));
  digitalWrite(chipSelect_, LOW);
  uint16_t frame = SPI.transfer16(0xFFFF);  // read ANGLECOM (0x3FFF) with read bit and parity
  digitalWrite(chipSelect_, HIGH);
  SPI.endTransaction();

  bool parityOk = (__builtin_popcount(frame) % 2) == 0;
  bool errorFlag = (frame & 0x4000) != 0;
  if (!parityOk || errorFlag) {
    if (errorFlag) {
      // Reading ERRFL clears the error flag
      SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE1));
      digitalWrite(chipSelect_, LOW);
      SPI.transfer16(0x4001);
      digitalWrite(chipSelect_, HIGH);
      SPI.endTransaction();
    }
    return false;
  }
  counts = frame & 0x3FFF;
  return true;
}

bool Encoder::readAs5600(uint16_t& counts) {
  Wire.beginTransmission(kAs5600Address);
  Wire.write(0x0C);  // RAW ANGLE
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  if (Wire.requestFrom(static_cast<uint8_t>(kAs5600Address), static_cast<uint8_t>(2)) != 2) {
    return false;
  }
  uint16_t high = Wire.read();
  uint16_t low = Wire.read();
  counts = ((high << 8) | low) & 0x0FFF;
  return true;
}

void Encoder::checkAs5600Magnet() {
  Wire.beginTransmission(kAs5600Address);
  Wire.write(0x0B);  // STATUS
  if (Wire.endTransmission(false) != 0) {
    return;
  }
  if (Wire.requestFrom(static_cast<uint8_t>(kAs5600Address), static_cast<uint8_t>(1)) != 1) {
    return;
  }
  uint8_t status = Wire.read();
  bool detected = status & 0x20;
  bool tooWeak = status & 0x10;
  bool tooStrong = status & 0x08;
  magnetOk_ = detected && !tooWeak && !tooStrong;
  if (!detected) {
    error_ = "AS5600: no magnet detected";
  } else if (tooWeak) {
    error_ = "AS5600: magnet too weak (too far)";
  } else if (tooStrong) {
    error_ = "AS5600: magnet too strong (too close)";
  }
}

void Encoder::sampleAbsolute() {
  uint16_t counts = 0;
  bool ok = (type_ == EncoderType::AS5047) ? readAs5047(counts) : readAs5600(counts);
  if (!ok) {
    if (badReads_ < 255) {
      badReads_++;
    }
    if (badReads_ > 20) {
      healthy_ = false;
      error_ = (type_ == EncoderType::AS5047) ? "AS5047: no valid reading" : "AS5600: no I2C reply";
    }
    return;
  }
  badReads_ = 0;

  int32_t resolution = static_cast<int32_t>(countsPerRev_);
  if (lastRaw_ >= 0) {
    int32_t delta = static_cast<int32_t>(counts) - lastRaw_;
    if (delta > resolution / 2) {
      turns_--;
    } else if (delta < -resolution / 2) {
      turns_++;
    }
  }
  lastRaw_ = counts;

  if (type_ == EncoderType::AS5600) {
    uint32_t now = millis();
    if (now - lastMagnetMs_ >= 200) {
      lastMagnetMs_ = now;
      checkAs5600Magnet();
    }
    healthy_ = magnetOk_;
    if (magnetOk_) {
      error_ = "";
    }
  } else {
    healthy_ = true;
    error_ = "";
  }
}

void Encoder::update() {
  if (!started_) {
    return;
  }
  uint32_t now = micros();

  if ((type_ == EncoderType::AS5047 || type_ == EncoderType::AS5600) && now - lastSampleUs_ >= kAbsoluteSamplePeriodUs) {
    lastSampleUs_ = now;
    sampleAbsolute();
  }

  uint32_t elapsed = now - lastVelocityUs_;
  if (elapsed >= kVelocityPeriodUs) {
    float angle = shaftAngle();
    float raw = (angle - lastVelocityAngle_) / (elapsed * 1e-6f);
    velocity_ += kVelocityFilter * (raw - velocity_);
    lastVelocityAngle_ = angle;
    lastVelocityUs_ = now;
  }
}

float Encoder::shaftAngle() const {
  float angle = 0.0f;
  if (type_ == EncoderType::Quadrature) {
    if (countsPerRev_ == 0) {
      return 0.0f;
    }
    angle = static_cast<float>(count_) * kTwoPi / static_cast<float>(countsPerRev_);
  } else if (type_ == EncoderType::AS5047 || type_ == EncoderType::AS5600) {
    if (lastRaw_ < 0) {
      return 0.0f;
    }
    angle = (static_cast<float>(turns_) + static_cast<float>(lastRaw_) / static_cast<float>(countsPerRev_)) * kTwoPi;
  }
  return reversed_ ? -angle : angle;
}

float Encoder::read() const {
  return shaftAngle() - zero_;
}

float Encoder::readDegrees() const {
  return read() * 57.2957795131f;
}

float Encoder::velocity() const {
  return velocity_;
}

void Encoder::setZero(float currentAngle) {
  zero_ = shaftAngle() - currentAngle;
}

Encoder& Encoder::setZeroOffset(float shaftRad) {
  if (isfinite(shaftRad)) {
    zero_ = shaftRad;
  }
  return *this;
}

bool Encoder::hasReading() const {
  if (type_ == EncoderType::Quadrature) {
    return true;
  }
  if (isAbsolute()) {
    return lastRaw_ >= 0;
  }
  return false;
}

}  // namespace dclab
