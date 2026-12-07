// A strict JSON reader for protocol v0 lines: no heap, no recursion.
//
// Validator::validate() accepts exactly what the Python codec's
// json.loads(..., object_pairs_hook=_no_duplicate_keys) accepts:
// RFC 8259 JSON plus the tokens NaN, Infinity and -Infinity, with no
// duplicate key in any object (keys compared after unescaping, so
// {"v":0,"v":0} is a duplicate). Everything else is rejected: single
// quotes, unquoted keys, comments, trailing commas, leading zeros, control
// characters in strings, bad escapes.
//
// The other functions read text that validate() accepted; they don't
// check it again. `p` is the text, `i` an index into it, `end` its length.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace robosim {
namespace protocol {
namespace json {

enum class Kind : uint8_t {
  Object,
  Array,
  String,
  Int,    // a number without fraction or exponent: Python reads it as int
  Float,  // a number with a fraction or exponent
  True,
  False,
  Null,
  NaN,
  Infinity,
  NegInfinity,
};

// A 512-byte payload nests at most ~256 deep and holds at most ~100 keys.
constexpr size_t kMaxDepth = 256;
constexpr size_t kMaxOpenKeys = 128;

class Validator {
 public:
  // True if text[0, len) is one JSON value as described above.
  bool validate(const char* text, size_t len);

 private:
  bool readKey(const char* p, size_t* i, size_t end, size_t base, size_t* top);

  uint16_t frames_[kMaxDepth];    // per open container: its first key in keys_, or kArray
  uint16_t keys_[kMaxOpenKeys];   // where the keys of the open objects start
};

size_t skipSpace(const char* p, size_t i, size_t end);
Kind kindAt(const char* p, size_t i);
// The index just past the value that starts at i.
size_t valueEnd(const char* p, size_t i, size_t end);
// True if the string at i (its opening quote) equals `ascii` once unescaped.
bool stringIs(const char* p, size_t i, const char* ascii);
// The string at i, unescaped, as UTF-8 (lone surrogates as 3 bytes, like
// Python's "surrogatepass"). Writes at most cap - 1 bytes and a NUL;
// returns the number written.
size_t stringToUtf8(const char* p, size_t i, char* out, size_t cap);
// The Int at i. False if it doesn't fit in int64_t (the sign is p[i] == '-').
bool toInt64(const char* p, size_t i, int64_t* out);
// The Int or Float at i, correctly rounded (strtod). May be +-inf for huge values.
double toDouble(const char* p, size_t i);

// Walks the members of the object that starts at `object`.
class MemberReader {
 public:
  MemberReader(const char* p, size_t object, size_t end) : p_(p), i_(object + 1), end_(end) {}
  bool next();  // false after the last member
  size_t key() const { return key_; }  // the key's opening quote
  size_t value() const { return value_; }

 private:
  const char* p_;
  size_t i_;
  size_t end_;
  size_t key_ = 0;
  size_t value_ = 0;
};

// Walks the elements of the array that starts at `array`.
class ElementReader {
 public:
  ElementReader(const char* p, size_t array, size_t end) : p_(p), i_(array + 1), end_(end) {}
  bool next();
  size_t value() const { return value_; }

 private:
  const char* p_;
  size_t i_;
  size_t end_;
  size_t value_ = 0;
};

}  // namespace json
}  // namespace protocol
}  // namespace robosim
