// Splits a byte stream into protocol v0 lines, one byte at a time.
//
// A line ends with '\n'. The framer keeps at most kMaxLine (518) bytes:
// a 512-byte payload, "*XXXX" and an optional '\r'. A longer line is
// reported once as Overflow and the rest of it, up to its '\n', is skipped,
// like Json0Decoder.feed() in the Python codec.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "protocol/messages.h"

namespace robosim {
namespace protocol {

class LineFramer {
 public:
  enum class Result : uint8_t {
    None,      // nothing yet
    Line,      // line() holds a complete line, without its '\n'
    Overflow,  // a line passed kMaxLine bytes: drop it as "too_long"
  };

  Result push(uint8_t byte);

  // The line after push() returned Line. Valid until the next push().
  const char* line() const { return buffer_; }
  size_t length() const { return length_; }

  void reset();

  /// The line buffer itself (kMaxLine + 1 bytes), for the decoder's bin1
  /// frames: a link uses one encoding at a time, so they share it (RAM on
  /// small boards). Call reset() before going back to lines.
  uint8_t* storage() { return reinterpret_cast<uint8_t*>(buffer_); }
  static constexpr size_t kStorageSize = kMaxLine + 1;

 private:
  char buffer_[kMaxLine + 1];
  size_t length_ = 0;
  bool discarding_ = false;  // skipping the tail of an over-long line
  bool complete_ = false;    // buffer_ holds a line that was handed out
};

}  // namespace protocol
}  // namespace robosim
