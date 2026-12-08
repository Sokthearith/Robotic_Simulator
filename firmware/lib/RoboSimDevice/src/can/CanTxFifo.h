// CanTxFifo: an ordered software transmit queue for a CAN back end whose
// controller has fewer transmit buffers than a burst needs, or sends its
// buffers out of order (the MCP2515: three buffers, equal priorities go
// highest number first). The back end pushes in send() and feeds the
// controller one frame at a time from the front, so frames reach the bus in
// the order they were sent (ADR-0014; the ODrive's enable sequence depends
// on it). Fixed ring, no heap; pure C++, it builds and is tested everywhere.
#pragma once

#include <stdint.h>

#include "ICanBus.h"

namespace robosim {

class CanTxFifo {
 public:
  static constexpr uint8_t kCapacity = 32;

  /// false: full (nothing queued).
  bool push(const CanFrame& frame) {
    if (count_ >= kCapacity) {
      return false;
    }
    items_[(head_ + count_) % kCapacity] = frame;
    ++count_;
    return true;
  }
  /// Queue `frame` ahead of every other (an urgent one). false: full.
  bool pushFront(const CanFrame& frame) {
    if (count_ >= kCapacity) {
      return false;
    }
    head_ = static_cast<uint8_t>((head_ + kCapacity - 1) % kCapacity);
    items_[head_] = frame;
    ++count_;
    return true;
  }
  /// The oldest frame, or nullptr when empty.
  const CanFrame* front() const { return count_ > 0 ? &items_[head_] : nullptr; }
  void pop() {
    if (count_ > 0) {
      head_ = static_cast<uint8_t>((head_ + 1) % kCapacity);
      --count_;
    }
  }
  void clear() { head_ = count_ = 0; }
  /// Remove every standard-id (11-bit) frame whose `id & mask == match`,
  /// keeping the others (extended ids included) in order. How many were removed.
  uint8_t removeMatching(uint32_t mask, uint32_t match) {
    uint8_t kept = 0;
    for (uint8_t i = 0; i < count_; ++i) {
      const CanFrame f = items_[(head_ + i) % kCapacity];
      if (f.extended || (f.id & mask) != match) {
        items_[(head_ + kept) % kCapacity] = f;
        ++kept;
      }
    }
    const uint8_t removed = static_cast<uint8_t>(count_ - kept);
    count_ = kept;
    return removed;
  }
  uint8_t size() const { return count_; }
  bool empty() const { return count_ == 0; }

 private:
  CanFrame items_[kCapacity];
  uint8_t head_ = 0;
  uint8_t count_ = 0;
};

}  // namespace robosim
