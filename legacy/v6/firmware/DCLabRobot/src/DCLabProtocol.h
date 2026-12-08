// Line framing shared with the studio backend:  {json}*CRC16\n
// CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over the JSON bytes, 4 uppercase hex digits.
// Lines starting with '#' are human-readable logs.
#pragma once

#include <Arduino.h>

namespace dclab {

uint16_t crc16(const char* data, size_t length);

void writeFrame(Print& out, const char* json, size_t length);

}  // namespace dclab
