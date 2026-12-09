// Protocol v0 sender (device side): device -> host messages to lines.
//
// The output is byte for byte what the Python codec's encode() writes for
// the same message (compact JSON, fields in the model's order, None fields
// left out, floats like Python's repr(), non-ASCII as \uXXXX), so the host
// decodes it unchanged. firmware/test/test_protocol checks this against
// lines exported from Python.
//
// After setEncoding(Encoding::Bin1) it writes binary protocol v1 frames
// instead (ADR-0020, DEVICE_PROTOCOL.md §8), byte for byte what Python's
// bin1.encode() writes: ACK and TELEMETRY as fixed structs, the rest as the
// same JSON without "v", "s" and "t", each COBS-encoded and ending in 0x00.
// firmware/test/test_protocol_bin1 checks it on frames exported from Python.
// Bin1Encoder is one that starts in bin1.
//
// No heap: the line (or frame) is built in a buffer inside the encoder.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "protocol/bin1.h"
#include "protocol/messages.h"

namespace robosim {
namespace protocol {

// Writes `x` the way Python's repr(float) does ("1.0", "0.1", "1e-05",
// "1.5e+16", "-0.0") into `out` (at least kMaxNumberText bytes) and returns
// the length. Returns 0 for NaN and infinity, which JSON can't carry.
// On AVR, where a double is a 32-bit float, it writes 7 significant digits
// (trailing zeros dropped) in the same layout: "0.1", "1.5708", "3.141593".
constexpr size_t kMaxNumberText = 32;
size_t formatDouble(double x, char* out);

// Compact JSON into a fixed buffer. ok() turns false if it overflows or a
// number isn't finite; the rest is then ignored.
class JsonWriter {
 public:
  JsonWriter(char* buffer, size_t capacity) : buffer_(buffer), capacity_(capacity) {}

  void beginObject();
  void endObject();
  void beginArray();
  void endArray();
  void key(const char* name);  // a plain ASCII name, written as is
  void stringKey(const char* utf8);  // any name, escaped like string()
  void string(const char* utf8);
  void integer(uint64_t value);
  void number(double value);
  void boolean(bool value);

  bool ok() const { return ok_; }
  size_t length() const { return length_; }

 private:
  static constexpr int kMaxDepth = 8;
  void beforeValue();
  void put(char c);
  void put(const char* text, size_t n);

  char* buffer_;
  size_t capacity_;
  size_t length_ = 0;
  bool ok_ = true;
  bool after_key_ = false;
  int depth_ = 0;
  bool first_[kMaxDepth] = {};
};

class Json0Encoder {
 public:
  explicit Json0Encoder(uint16_t first_seq = 0) : seq_(first_seq) {}

  // Each call builds one line in line(), ending in '\n', and returns its
  // length. It returns 0, and uses no sequence number, when the message
  // doesn't fit in 512 bytes or holds a NaN or infinity. In bin1 the same
  // calls build one frame, ending in 0x00 (0 also for a telemetry value
  // beyond float32, or rows without values).
  size_t helloAck(const HelloAck& m);
  // CAPABILITIES over one or more lines (ADR-0009). Call it with
  // *next_channel = 0, send the line, and call again while
  // *next_channel < m.channel_count. Every line but the last carries
  // "more": true. The split is the same as split_capabilities() in Python.
  // Returns 0 if one channel alone doesn't fit in a line.
  size_t capabilities(const Capabilities& m, size_t* next_channel);
  size_t status(const Status& m);
  size_t ack(uint16_t re);
  size_t nack(uint16_t re, const char* code, const char* msg);
  size_t feedback(const Feedback& m);
  size_t telemetry(const Telemetry& m);
  size_t fault(const Fault& m);
  // Phase 7: GAINS (ADR-0027) and TEST_MOVE_DONE (ADR-0029).
#if ROBOSIM_GET_GAINS
  size_t gains(const Gains& m);
#endif
#if ROBOSIM_TEST_MOVE
  size_t testMoveDone(const TestMoveDone& m);
#endif

  // json0 (v0 lines, the default) or bin1 frames, from the next call on.
  // Without ROBOSIM_BIN1, Bin1 is ignored.
  void setEncoding(Encoding encoding) { encoding_ = kBin1 ? encoding : Encoding::Json0; }
  Encoding encoding() const { return encoding_; }

  // The last line built (NUL-terminated in v0; a bin1 frame may hold NULs only
  // as its last byte) and its length.
  const char* line() const { return line_; }
  size_t length() const { return length_; }
  // The "s" of the last line built.
  uint16_t lastSeq() const { return last_seq_; }
  SequenceCounter& sequence() { return seq_; }

 private:
  bool bin1() const { return kBin1 && encoding_ == Encoding::Bin1; }
  // A writer for the message's JSON: the whole line in v0, the payload in bin1.
  JsonWriter writer();
  size_t finish(JsonWriter& w);
  size_t fail();  // nothing built: returns 0
  // bin1: header, `payload` bytes already at line_ + kFrameAt + kBin1Header,
  // CRC, COBS in place, 0x00.
  size_t finishFrame(size_t payload);
  // v0: {"v":0,"s":..,"re":..,"t":..; bin1: {"re":.. (the rest is in the header).
  void writeEnvelope(JsonWriter& w, uint16_t s, const uint16_t* re, const char* type,
                     uint8_t type_id);

  // bin1 frames start this far into line_, so COBS can encode them in place.
  static constexpr size_t kFrameAt = 3;
  static_assert(kFrameAt + kMaxBlock + 1 <= kMaxPayload + 8, "a bin1 frame must fit line_");

  Encoding encoding_ = Encoding::Json0;
  uint8_t type_id_ = 0;  // bin1: the type of the frame being built
  SequenceCounter seq_;
  uint16_t last_seq_ = 0;
  size_t length_ = 0;
  char line_[kMaxPayload + 8] = {};  // payload + "*XXXX\n" + NUL; or a bin1 frame
};

// A Json0Encoder that starts in bin1: for tests and tools.
class Bin1Encoder : public Json0Encoder {
 public:
  explicit Bin1Encoder(uint16_t first_seq = 0) : Json0Encoder(first_seq) {
    setEncoding(Encoding::Bin1);
  }
};

}  // namespace protocol
}  // namespace robosim
