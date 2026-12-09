// Binary protocol v1, encoding "bin1" (ADR-0020, docs/DEVICE_PROTOCOL.md §8):
// COBS frames, fixed little-endian structs for the fast messages, the v0 JSON
// object for the others.
//
//     COBS( [ver = 1][type u8][s u16][payload ...][CRC-16 u16] ) 0x00
//
// The messages don't change (protocol/messages.h): the same types, fields,
// sequence numbers and replies as v0. Json0Decoder and Json0Encoder speak
// either encoding (setEncoding()); this header holds what both need: the type
// ids, the fast layouts' flags and the byte helpers. A session always starts
// in v0; SET_ENCODING switches it (Device.cpp).
//
// ROBOSIM_BIN1 (default 1) compiles bin1 in. A board too small for it builds
// with -D ROBOSIM_BIN1=0 (platformio.ini): HELLO_ACK then lists only "json0"
// and SET_ENCODING bin1 is refused with NACK CONFIG.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "protocol/messages.h"

#ifndef ROBOSIM_BIN1
#define ROBOSIM_BIN1 1
#endif

namespace robosim {
namespace protocol {

/// The encodings a link can use (HELLO_ACK `encodings`).
enum class Encoding : uint8_t { Json0, Bin1 };

/// Whether this build speaks bin1.
constexpr bool kBin1 = ROBOSIM_BIN1 != 0;

/// The `ver` byte of every frame (the frame format; every message keeps v: 0).
constexpr uint8_t kBin1Version = 1;
/// Bytes of one frame before COBS: header, payload and CRC.
constexpr size_t kMaxFrame = 512;
constexpr size_t kBin1Header = 4;  // ver, type, s (u16)
constexpr size_t kBin1Crc = 2;
constexpr size_t kMinFrame = kBin1Header + kBin1Crc;
/// The most payload a frame carries (506 bytes).
constexpr size_t kMaxBin1Payload = kMaxFrame - kMinFrame;
/// Bytes of one frame after COBS, without its 0x00 (515).
constexpr size_t kMaxBlock = kMaxFrame + kMaxFrame / 254 + 1;

// Flag bits of SET_POSITION, SET_VELOCITY and STOP (§8 "Fast layouts").
constexpr uint8_t kFlagVelMax = 0x01;   // SET_POSITION: vel_max is given
constexpr uint8_t kFlagAckGiven = 0x02;  // SET_POSITION, SET_VELOCITY: ack is given ...
constexpr uint8_t kFlagAckTrue = 0x04;   // ... and it is true
constexpr uint8_t kFlagChGiven = 0x01;   // STOP: ch is given (else every channel)

// Payload sizes of the fast host messages.
constexpr size_t kSetPositionSize = 18;  // ch u8, flags u8, pos f64, vel_max f64
constexpr size_t kSetVelocitySize = 10;  // ch u8, flags u8, vel f64
constexpr size_t kStopSize = 3;          // flags u8, ch u8, mode u8

// Type ids: host -> device below 0x80, device -> host from 0x81.
constexpr uint8_t kTypeAck = 0x84;
constexpr uint8_t kTypeHelloAck = 0x81;
constexpr uint8_t kTypeCapabilities = 0x82;
constexpr uint8_t kTypeStatus = 0x83;
constexpr uint8_t kTypeNack = 0x85;
constexpr uint8_t kTypeFeedback = 0x86;
constexpr uint8_t kTypeTelemetry = 0x87;
constexpr uint8_t kTypeFault = 0x88;
constexpr uint8_t kTypeGains = 0x89;         // Phase 7, ADR-0027
constexpr uint8_t kTypeTestMoveDone = 0x8A;  // Phase 7, ADR-0029

/// The bin1 type id of a host message (0x01 HELLO ... 0x10 SET_ENCODING,
/// 0x11 GET_GAINS, 0x12 TEST_MOVE).
constexpr uint8_t bin1TypeId(HostType type) { return static_cast<uint8_t>(type) + 1; }
/// The host message with that type id; false for any other id (and for a
/// type this build leaves out, as hostTypeName() says).
bool hostTypeFromId(uint8_t id, HostType* out);
/// Whether a host message has a fixed layout (else it carries a JSON object).
bool isFastHostType(HostType type);
/// The name of any type id, host or device ("ACK" for 0x84), for a dropped
/// frame's `t`. Copies at most `cap` - 1 bytes and a NUL into `out`; false
/// (and "") for an id that has no type.
bool bin1TypeName(uint8_t id, char* out, size_t cap);

// ---- Little-endian bytes --------------------------------------------------------

inline uint16_t readU16(const uint8_t* p) {
  return static_cast<uint16_t>(p[0] | (static_cast<uint16_t>(p[1]) << 8));
}
inline void writeU16(uint8_t* p, uint16_t x) {
  p[0] = static_cast<uint8_t>(x);
  p[1] = static_cast<uint8_t>(x >> 8);
}
void writeU64(uint8_t* p, uint64_t x);
/// An IEEE 754 binary64, as the host sent it. Where double is 32 bits (AVR)
/// it is rounded to the nearest float (infinite when beyond float's range).
double readF64(const uint8_t* p);
/// `x` as an IEEE 754 binary32. false when it isn't finite or rounds to
/// infinity (beyond float's range): bin1 doesn't send it, as Python doesn't.
bool writeF32(uint8_t* p, double x);

}  // namespace protocol
}  // namespace robosim
