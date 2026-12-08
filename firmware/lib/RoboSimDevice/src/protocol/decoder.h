// Protocol v0 receiver (device side): bytes in, host messages out.
//
//   {"v":0,"s":17,"t":"SET_POSITION","ch":0,"pos":1.5708}*73F9\n
//
// Json0Decoder applies the receiving rules of docs/DEVICE_PROTOCOL.md §2
// exactly like the Python codec (backend/.../hardware/protocol/json0.py,
// Json0Decoder("host")): the same lines are accepted, and the same lines are
// dropped, for the same reason. firmware/test/test_protocol checks this on
// thousands of lines exported from Python by tools/make_protocol_vectors.py.
//
// It also speaks binary protocol v1 (bin1, ADR-0020, DEVICE_PROTOCOL.md §8)
// after setEncoding(Encoding::Bin1): COBS frames ending in 0x00, decoded to the
// same messages, dropped for the same reasons as Bin1Decoder("host") in
// Python (bin1.py). firmware/test/test_protocol_bin1 checks it on the frames
// tools/make_protocol_vectors.py exports. A bin1 frame is decoded into the
// line buffer, so bin1 adds only a few bytes of state.
//
// No heap: everything lives in the decoder object (about 2 KB).
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "protocol/bin1.h"
#include "protocol/framer.h"
#include "protocol/json_scan.h"
#include "protocol/messages.h"

namespace robosim {
namespace protocol {

// Why a line was dropped (DEVICE_PROTOCOL §2). Dropped lines are counted.
enum class DropReason : uint8_t {
  Framing,      // no "*CRC" suffix, or a malformed one (lowercase hex too)
  TooLong,      // payload over 512 bytes
  Encoding,     // bytes that aren't ASCII
  Crc,          // checksum mismatch
  Json,         // not a JSON object, or a duplicate key
  Version,      // "v" is not the integer 0: answer NACK UNSUPPORTED_VERSION
  UnknownType,  // "t" isn't a host -> device message: answer NACK UNKNOWN_TYPE
  Invalid,      // right type, wrong fields: answer NACK INVALID
  // bin1 only (§8 "Receiving"); bin1 also uses Crc, Version, UnknownType, Invalid.
  Cobs,    // not valid COBS (a code byte that runs past the end)
  Length,  // shorter than header + CRC, over 512 bytes, no 0x00 within 515, or the
           // wrong size for a fast type
};
constexpr size_t kDropReasonCount = 10;

// "framing", "too_long", ... as in the Python codec.
const char* dropReasonName(DropReason reason);

constexpr size_t kMaxDroppedType = 23;

struct DroppedLine {
  DropReason reason;
  // The line's "s" when the payload got far enough to read it (an integer
  // 0..65535), so a device can still NACK with "re" (§6).
  bool has_s;
  uint16_t s;
  // The line's "t" when it is a string, UTF-8, cut at 23 bytes. In bin1: the
  // name of the frame's type id, when it has one.
  bool has_t;
  char t[kMaxDroppedType + 1];
};

struct DecoderStats {
  uint32_t received;
  uint32_t debug;
  uint32_t dropped[kDropReasonCount];  // indexed by DropReason

  uint32_t droppedFor(DropReason reason) const { return dropped[static_cast<size_t>(reason)]; }
};

enum class DecodeEvent : uint8_t {
  None,     // nothing yet (or an empty line)
  Message,  // message() holds a valid host -> device message
  Debug,    // a "#" line: debugText()
  Dropped,  // dropped() says why
};

class Json0Decoder {
 public:
  Json0Decoder();

  // Feed one received byte. Returns the event for a completed line, if any.
  DecodeEvent feed(uint8_t byte);

  // Decode one whole line, without its '\n'. feed() calls this in v0.
  DecodeEvent decodeLine(const char* line, size_t length);

  // The encoding feed() reads: Json0 (v0 lines, the default) or Bin1. A
  // change starts from an empty buffer: a partial line or frame is gone.
  // Without ROBOSIM_BIN1, Bin1 is ignored.
  void setEncoding(Encoding encoding);
  Encoding encoding() const { return encoding_; }

  // Decode one bin1 frame after COBS (header, payload, CRC). feed() calls it
  // in bin1. A JSON payload gets a NUL written after it, over the checked CRC.
  DecodeEvent decodeFrame(uint8_t* frame, size_t length);

  // The last Message event. A copy is safe to keep (no pointers inside).
  const HostMessage& message() const { return message_; }
  // The last Dropped event.
  const DroppedLine& dropped() const { return dropped_; }
  // The last Debug event: the text after '#', trimmed, not NUL-terminated.
  // It points into the line, so it is valid until the next feed().
  const char* debugText() const { return debug_; }
  size_t debugLength() const { return debug_length_; }

  const DecoderStats& stats() const { return stats_; }
  void resetStats();

 private:
  DecodeEvent drop(DropReason reason);
  bool readFields(const char* p, size_t object, size_t end);
  DecodeEvent feedBin1(uint8_t byte);
  void resetBin1();
  bool readFastFields(const uint8_t* payload, size_t length, bool* bad_length);
  DecodeEvent readJsonBody(char* payload, size_t length);

  LineFramer framer_;
  json::Validator validator_;
  HostMessage message_;
  DroppedLine dropped_;
  const char* debug_ = nullptr;
  size_t debug_length_ = 0;
  DecoderStats stats_;
  Encoding encoding_ = Encoding::Json0;
  // bin1 receive state: the block so far, decoded into framer_.storage().
  uint16_t block_length_ = 0;  // COBS bytes of this block (0x00 not counted), or kDiscarding
  uint16_t frame_length_ = 0;  // bytes decoded from it (kept up to kMaxFrame)
  uint8_t run_left_ = 0;       // data bytes left in the current COBS piece
  bool zero_due_ = false;      // the piece's code was below 0xFF: a 0x00 if more follows
};

// A Json0Decoder that starts in bin1: for tests and tools.
class Bin1Decoder : public Json0Decoder {
 public:
  Bin1Decoder() { setEncoding(Encoding::Bin1); }
};

// ---- CONFIGURE_JOINT driver settings -------------------------------------------
// `object` is ConfigureJointMessage::motor() or ::encoder(): a JSON object the
// decoder has checked. They return false when the key is missing or its
// value has another type.

bool hasSetting(const char* object, const char* key);                   // the key, any value
bool settingNumber(const char* object, const char* key, double* out);  // a finite number
bool settingInt(const char* object, const char* key, int64_t* out);    // an integer
bool settingBool(const char* object, const char* key, bool* out);
// A string, UTF-8, cut at cap - 1 bytes and NUL-terminated.
bool settingString(const char* object, const char* key, char* out, size_t cap);

}  // namespace protocol
}  // namespace robosim
