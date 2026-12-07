#include "protocol/framer.h"

namespace robosim {
namespace protocol {

void LineFramer::reset() {
  length_ = 0;
  discarding_ = false;
  complete_ = false;
}

LineFramer::Result LineFramer::push(uint8_t byte) {
  if (complete_) {
    length_ = 0;
    complete_ = false;
  }
  if (byte == '\n') {
    if (discarding_) {  // the end of an over-long line, already reported
      discarding_ = false;
      length_ = 0;
      return Result::None;
    }
    buffer_[length_] = '\0';
    complete_ = true;
    return Result::Line;
  }
  if (discarding_) return Result::None;
  if (length_ == kMaxLine) {
    // No line end in sight: report it once and skip to the next '\n'.
    discarding_ = true;
    length_ = 0;
    return Result::Overflow;
  }
  buffer_[length_++] = static_cast<char>(byte);
  return Result::None;
}

}  // namespace protocol
}  // namespace robosim
