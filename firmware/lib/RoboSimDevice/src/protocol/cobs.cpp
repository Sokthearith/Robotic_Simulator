#include "protocol/cobs.h"

namespace robosim {
namespace protocol {

size_t cobsEncode(const uint8_t* data, size_t n, uint8_t* out) {
  // `o` stays at most 1 + i + (full runs so far) while reading data[i], so
  // with `out` that many bytes ahead of `data` nothing unread is overwritten.
  size_t code_at = 0;  // where the code byte of the current piece goes
  size_t o = 1;
  uint8_t code = 1;
  bool full = false;  // a full run of 254 just ended, and nothing came after it
  for (size_t i = 0; i < n; ++i) {
    const uint8_t byte = data[i];
    full = false;
    if (byte == 0) {
      out[code_at] = code;
      code_at = o++;
      code = 1;
      continue;
    }
    out[o++] = byte;
    if (++code == 0xFF) {
      out[code_at] = code;
      code_at = o++;
      code = 1;
      full = true;
    }
  }
  if (full) return o - 1;  // the data ended with a full run: no empty piece after it
  out[code_at] = code;
  return o;
}

long cobsDecode(const uint8_t* block, size_t n, uint8_t* out) {
  if (n == 0) return -1;
  size_t o = 0;
  size_t i = 0;
  while (i < n) {
    const uint8_t code = block[i];
    if (code == 0 || i + code > n) return -1;
    for (size_t k = i + 1; k < i + code; ++k) {
      if (block[k] == 0) return -1;
      out[o++] = block[k];
    }
    i += code;
    if (code != 0xFF && i < n) out[o++] = 0;
  }
  return static_cast<long>(o);
}

}  // namespace protocol
}  // namespace robosim
