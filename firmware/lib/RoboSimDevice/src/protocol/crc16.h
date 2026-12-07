// CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no final XOR.
// The check value (CRC of the ASCII bytes "123456789") is 0x29B1.
// Same as backend/src/robotic_simulator/hardware/protocol/crc.py.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace robosim {
namespace protocol {

constexpr uint16_t kCrcInit = 0xFFFF;

// CRC of `len` bytes. Pass the previous result as `crc` to continue a running CRC.
uint16_t crc16(const void* data, size_t len, uint16_t crc = kCrcInit);

}  // namespace protocol
}  // namespace robosim
