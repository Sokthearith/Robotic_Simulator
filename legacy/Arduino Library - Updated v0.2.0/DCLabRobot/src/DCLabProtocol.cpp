#include "DCLabProtocol.h"

namespace dclab {

uint16_t crc16(const char* data, size_t length) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < length; i++) {
    crc ^= static_cast<uint16_t>(static_cast<uint8_t>(data[i])) << 8;
    for (int bit = 0; bit < 8; bit++) {
      crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021) : static_cast<uint16_t>(crc << 1);
    }
  }
  return crc;
}

void writeFrame(Print& out, const char* json, size_t length) {
  char suffix[8];
  snprintf(suffix, sizeof(suffix), "*%04X\n", crc16(json, length));
  out.write(reinterpret_cast<const uint8_t*>(json), length);
  out.write(reinterpret_cast<const uint8_t*>(suffix), 6);
}

}  // namespace dclab
