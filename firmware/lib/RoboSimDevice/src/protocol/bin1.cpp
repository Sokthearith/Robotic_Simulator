#include "protocol/bin1.h"

#include <float.h>
#include <math.h>
#include <string.h>

#include "compat.h"

#if defined(__AVR__)
#include <avr/pgmspace.h>
#endif

namespace robosim {
namespace protocol {

// The ids of DEVICE_PROTOCOL.md §8 follow HostType's order.
static_assert(bin1TypeId(HostType::Hello) == 0x01, "bin1 type ids follow HostType");
static_assert(bin1TypeId(HostType::SetPosition) == 0x07, "bin1 type ids follow HostType");
static_assert(bin1TypeId(HostType::Heartbeat) == 0x0B, "bin1 type ids follow HostType");
static_assert(bin1TypeId(HostType::Stop) == 0x0C, "bin1 type ids follow HostType");
static_assert(bin1TypeId(HostType::SetGains) == 0x0F, "bin1 type ids follow HostType");
static_assert(bin1TypeId(HostType::SetEncoding) == 0x10, "bin1 type ids follow HostType");
static_assert(bin1TypeId(HostType::GetGains) == 0x11, "bin1 type ids follow HostType");
static_assert(bin1TypeId(HostType::TestMove) == 0x12, "bin1 type ids follow HostType");
static_assert(kHostTypeCount == 0x12, "a new host message needs its bin1 type id in §8");
static_assert(kMaxBlock == 515, "DEVICE_PROTOCOL.md §8: 515 bytes after COBS");

bool hostTypeFromId(uint8_t id, HostType* out) {
  if (id < 1 || id > kHostTypeCount) return false;
  const HostType type = static_cast<HostType>(id - 1);
  if (hostTypeName(type) == nullptr) return false;  // left out of this build
  *out = type;
  return true;
}

bool isFastHostType(HostType type) {
  return type == HostType::SetPosition || type == HostType::SetVelocity ||
         type == HostType::Heartbeat || type == HostType::Stop;
}

namespace {

// Device -> host names, 0x81 ... 0x8A: only for a dropped frame's `t` (a host
// sent a device message). In flash on AVR, where string literals cost RAM.
constexpr size_t kDeviceNameSize = 15;
#if defined(__AVR__)
const char kDeviceNames[][kDeviceNameSize] PROGMEM = {
#else
const char kDeviceNames[][kDeviceNameSize] = {
#endif
    "HELLO_ACK", "CAPABILITIES", "STATUS", "ACK",   "NACK",
    "FEEDBACK",  "TELEMETRY",    "FAULT",  "GAINS", "TEST_MOVE_DONE",
};
constexpr size_t kDeviceNameCount = sizeof(kDeviceNames) / sizeof(kDeviceNames[0]);

void copyName(char* out, size_t cap, const char* name, bool in_flash) {
  if (cap == 0) return;
#if defined(__AVR__)
  if (in_flash) {
    strncpy_P(out, name, cap - 1);
    out[cap - 1] = '\0';
    return;
  }
#else
  (void)in_flash;
#endif
  strncpy(out, name, cap - 1);
  out[cap - 1] = '\0';
}

}  // namespace

bool bin1TypeName(uint8_t id, char* out, size_t cap) {
  HostType type;
  if (hostTypeFromId(id, &type)) {
    copyName(out, cap, hostTypeName(type), false);
    return true;
  }
  if (id >= 0x81 && id < 0x81 + kDeviceNameCount) {
    copyName(out, cap, kDeviceNames[id - 0x81], true);
    return true;
  }
  if (cap > 0) out[0] = '\0';
  return false;
}

void writeU64(uint8_t* p, uint64_t x) {
  for (int i = 0; i < 8; ++i) p[i] = static_cast<uint8_t>(x >> (8 * i));
}

double readF64(const uint8_t* p) {
  uint64_t bits = 0;
  for (int i = 0; i < 8; ++i) bits |= static_cast<uint64_t>(p[i]) << (8 * i);
#if __SIZEOF_DOUBLE__ == 8
  double x;
  memcpy(&x, &bits, sizeof(x));
  return x;
#else
  // double is a 32-bit float here (AVR): round the binary64 to it.
  const bool negative = (bits >> 63) != 0;
  const int exponent = static_cast<int>((bits >> 52) & 0x7FF);
  const uint64_t mantissa = bits & ((static_cast<uint64_t>(1) << 52) - 1);
  float x;
  if (exponent == 0x7FF) {
    x = mantissa != 0 ? NAN : INFINITY;
  } else if (exponent == 0) {
    x = 0.0f;  // zero, or a subnormal far below float's range
  } else {
    // The top 32 of the 53 significant bits, as an exact uint32_t, then scaled.
    const uint64_t significand = mantissa | (static_cast<uint64_t>(1) << 52);
    const uint32_t top = static_cast<uint32_t>(significand >> 21);
    x = ldexp(static_cast<float>(top), exponent - 1075 + 21);
  }
  return negative ? -x : x;
#endif
}

bool writeF32(uint8_t* p, double x) {
  if (!robosim::isfinite(x)) return false;
#if __SIZEOF_DOUBLE__ == 8
  // Rounds to infinity from 2^128 - 2^103 up (half a unit past FLT_MAX).
  if (robosim::fabs(x) >= 0x1.ffffffp127) return false;
#endif
  const float f = static_cast<float>(x);
  uint32_t bits;
  memcpy(&bits, &f, sizeof(bits));
  for (int i = 0; i < 4; ++i) p[i] = static_cast<uint8_t>(bits >> (8 * i));
  return true;
}

}  // namespace protocol
}  // namespace robosim
