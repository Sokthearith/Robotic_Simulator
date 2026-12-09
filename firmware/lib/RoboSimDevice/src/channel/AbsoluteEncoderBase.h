// AbsoluteEncoderBase: the shared part of an absolute (one-turn) magnetic
// encoder, AS5047 on SPI or AS5600 on I2C (Phase 7; encoder types
// "as5047_spi" and "as5600"). Pure C++: a board driver only says how to read
// the raw angle (readRaw), this class does the rest:
//
// - multi-turn: each tick the change since the last reading is taken the
//   short way round (|change| < half a turn), so the count keeps going past
//   a full turn. At a 1 kHz tick that holds up to cpr/2 counts per tick
//   (500 rev/s): far beyond any joint;
// - position() = count × 2π / cpr, starting at the absolute angle read by
//   begin() (so it is the shaft's angle within its first turn). Not zeroed:
//   SET_ZERO is applied by the Channel;
// - velocity(): the change per tick through a first-order low-pass filter;
// - healthy(): false once kMaxBadReads readings in a row failed (no answer,
//   a parity or error flag, no magnet). It comes back when readings do; the
//   Channel has latched ENCODER by then. While readings fail the position
//   holds its last value.
//
// Threading: update() runs in the control task (Channel::update, under the
// board lock), like every IEncoder.
#pragma once

#include <stdint.h>

#include "../compat.h"
#include "IEncoder.h"
#include "Types.h"

namespace robosim {

class AbsoluteEncoderBase : public IEncoder {
 public:
  /// Failed readings in a row before the encoder is unhealthy.
  static constexpr uint8_t kMaxBadReads = 3;
  /// Velocity filter time constant (s).
  static constexpr float kVelocityTauS = 0.005f;

  /// `counts_per_rev`: 16384 for the AS5047 (14 bits), 4096 for the AS5600.
  /// `invert`: count the other way (the magnet seen from the other side).
  AbsoluteEncoderBase(uint16_t counts_per_rev, bool invert)
      : cpr_(counts_per_rev), invert_(invert) {}

  bool begin() override {
    have_last_ = false;
    bad_ = kMaxBadReads;
    velocity_ = 0.0f;
    if (!startHardware()) {
      return false;
    }
    // Two tries: some sensors answer the request before (AS5047 SPI).
    for (int i = 0; i < 2 && !have_last_; ++i) {
      sample(0.0f);
    }
    return have_last_;
  }

  void update(float dt) override { sample(dt); }

  int32_t readCounts() const override { return invert_ ? -counts_ : counts_; }
  float position() const override {
    return static_cast<float>(readCounts()) * (kTwoPi / static_cast<float>(cpr_));
  }
  float velocity() const override { return velocity_; }
  bool healthy() const override { return have_last_ && bad_ < kMaxBadReads; }

  uint16_t countsPerRev() const { return cpr_; }
  /// The last raw angle read, 0 .. cpr - 1 (diagnostics).
  uint16_t lastRaw() const { return last_; }

 protected:
  /// Start the bus and the sensor. false: it can't be used.
  virtual bool startHardware() = 0;
  /// One raw angle, 0 .. cpr - 1. false: no answer, or the sensor flagged
  /// an error (parity, no magnet).
  virtual bool readRaw(uint16_t* raw) = 0;

 private:
  void sample(float dt) {
    uint16_t raw = 0;
    if (!readRaw(&raw) || raw >= cpr_) {
      if (bad_ < kMaxBadReads) {
        ++bad_;
      }
      return;
    }
    bad_ = 0;
    if (!have_last_) {
      have_last_ = true;
      last_ = raw;
      counts_ = raw;
      return;
    }
    int32_t delta = static_cast<int32_t>(raw) - static_cast<int32_t>(last_);
    const int32_t half = static_cast<int32_t>(cpr_ / 2);
    if (delta > half) {
      delta -= cpr_;
    } else if (delta < -half) {
      delta += cpr_;
    }
    last_ = raw;
    counts_ += delta;
    if (dt > 0.0f) {
      const float rad = static_cast<float>(invert_ ? -delta : delta) *
                        (kTwoPi / static_cast<float>(cpr_));
      velocity_ += dt / (kVelocityTauS + dt) * (rad / dt - velocity_);
    }
  }

  uint16_t cpr_;
  bool invert_;
  bool have_last_ = false;
  uint8_t bad_ = kMaxBadReads;
  uint16_t last_ = 0;
  int32_t counts_ = 0;
  float velocity_ = 0.0f;
};

/// The sensors' reply formats, shared by the board drivers and the tests.
namespace magnetic {

/// An AS5047 SPI reply frame: bit 15 even parity over all 16 bits, bit 14
/// the error flag, bits 13..0 the angle. false: a parity error or the flag.
inline bool as5047Decode(uint16_t frame, uint16_t* angle) {
  if (__builtin_parity(frame) != 0 || (frame & 0x4000u) != 0) {
    return false;
  }
  *angle = frame & 0x3FFFu;
  return true;
}

/// An AS5600's STATUS and RAW ANGLE (high, low) registers. false: no
/// magnet (STATUS bit MD, 0x20, clear).
inline bool as5600Decode(uint8_t status, uint8_t high, uint8_t low, uint16_t* angle) {
  if ((status & 0x20u) == 0) {
    return false;
  }
  *angle = static_cast<uint16_t>(((high & 0x0Fu) << 8) | low);
  return true;
}

}  // namespace magnetic

}  // namespace robosim
