#include "protocol/json_scan.h"

#include <stdlib.h>
#include <string.h>

namespace robosim {
namespace protocol {
namespace json {

namespace {

// frames_ entry of an open array (an object's is its first key in keys_).
constexpr uint8_t kArray = 0xFF;
static_assert(kMaxOpenKeys < kArray, "a frame must hold any key index");
// keys_ holds positions in the line, in 16 bits.
constexpr size_t kMaxText = 0xFFFF;

bool isDigit(char c) { return c >= '0' && c <= '9'; }

bool isSpace(char c) { return c == ' ' || c == '\t' || c == '\r' || c == '\n'; }

int hexValue(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

uint32_t hex4(const char* p) {
  uint32_t value = 0;
  for (int k = 0; k < 4; ++k) value = (value << 4) | static_cast<uint32_t>(hexValue(p[k]));
  return value;
}

// The index after the string that starts at i, or 0 if it isn't valid.
size_t scanString(const char* p, size_t i, size_t end) {
  for (++i; i < end;) {
    const unsigned char c = static_cast<unsigned char>(p[i]);
    if (c == '"') return i + 1;
    if (c < 0x20) return 0;  // json.loads(strict=True): no raw control characters
    if (c != '\\') {
      ++i;
      continue;
    }
    if (i + 1 >= end) return 0;
    const char e = p[i + 1];
    if (e == 'u') {
      if (i + 6 > end) return 0;
      for (size_t k = i + 2; k < i + 6; ++k) {
        if (hexValue(p[k]) < 0) return 0;
      }
      i += 6;
    } else if (strchr("\"\\/bfnrt", e) != nullptr && e != '\0') {
      i += 2;
    } else {
      return 0;
    }
  }
  return 0;
}

size_t match(const char* p, size_t i, size_t end, const char* literal) {
  const size_t n = strlen(literal);
  if (i + n > end || memcmp(p + i, literal, n) != 0) return 0;
  return i + n;
}

// Python's NUMBER_RE: -?(0|[1-9]\d*)(\.\d+)?([eE][-+]?\d+)?
// Returns the index after the match (0 if there is none). Whatever follows
// must then be a delimiter, which the caller checks.
size_t scanNumber(const char* p, size_t i, size_t end) {
  size_t j = i;
  if (j < end && p[j] == '-') ++j;
  if (j >= end) return 0;
  if (p[j] == '0') {
    ++j;
  } else if (p[j] >= '1' && p[j] <= '9') {
    while (j < end && isDigit(p[j])) ++j;
  } else {
    return 0;
  }
  if (j + 1 < end && p[j] == '.' && isDigit(p[j + 1])) {
    j += 2;
    while (j < end && isDigit(p[j])) ++j;
  }
  if (j < end && (p[j] == 'e' || p[j] == 'E')) {
    size_t k = j + 1;
    if (k < end && (p[k] == '+' || p[k] == '-')) ++k;
    if (k < end && isDigit(p[k])) {
      while (k < end && isDigit(p[k])) ++k;
      j = k;
    }
  }
  return j;
}

size_t scanScalar(const char* p, size_t i, size_t end) {
  switch (p[i]) {
    case '"':
      return scanString(p, i, end);
    case 't':
      return match(p, i, end, "true");
    case 'f':
      return match(p, i, end, "false");
    case 'n':
      return match(p, i, end, "null");
    case 'N':
      return match(p, i, end, "NaN");
    case 'I':
      return match(p, i, end, "Infinity");
    case '-':
      if (i + 1 < end && p[i + 1] == 'I') return match(p, i, end, "-Infinity");
      return scanNumber(p, i, end);
    default:
      return isDigit(p[i]) ? scanNumber(p, i, end) : 0;
  }
}

size_t stringEnd(const char* p, size_t i) {
  for (++i; p[i] != '"'; ++i) {
    if (p[i] == '\\') ++i;  // skip the escaped character; \uXXXX digits are plain
  }
  return i + 1;
}

// Code units of a validated string: ASCII characters and escapes.
struct Units {
  const char* p;
  size_t i;  // just after the opening quote

  bool next(uint32_t* unit) {
    const char c = p[i];
    if (c == '"') return false;
    if (c != '\\') {
      *unit = static_cast<unsigned char>(c);
      ++i;
      return true;
    }
    const char e = p[i + 1];
    i += 2;
    switch (e) {
      case 'b':
        *unit = '\b';
        break;
      case 'f':
        *unit = '\f';
        break;
      case 'n':
        *unit = '\n';
        break;
      case 'r':
        *unit = '\r';
        break;
      case 't':
        *unit = '\t';
        break;
      case 'u':
        *unit = hex4(p + i);
        i += 4;
        break;
      default:  // '"', '\\', '/'
        *unit = static_cast<unsigned char>(e);
    }
    return true;
  }
};

// Equal as Python strings. Python joins an escaped surrogate pair into one
// code point, but no other spelling gives that code point in an ASCII line,
// so comparing code units is the same.
bool stringsEqual(const char* p, size_t a, size_t b) {
  Units ua{p, a + 1};
  Units ub{p, b + 1};
  for (;;) {
    uint32_t x = 0;
    uint32_t y = 0;
    const bool more_a = ua.next(&x);
    const bool more_b = ub.next(&y);
    if (more_a != more_b) return false;
    if (!more_a) return true;
    if (x != y) return false;
  }
}

}  // namespace

bool Validator::readKey(const char* p, size_t* i, size_t end, size_t base, size_t* top) {
  if (*i >= end || p[*i] != '"') return false;
  const size_t after = scanString(p, *i, end);
  if (after == 0) return false;
  for (size_t k = base; k < *top; ++k) {
    if (stringsEqual(p, keys_[k], *i)) return false;  // a duplicate key
  }
  if (*top == kMaxOpenKeys) return false;  // can't happen within 512 bytes
  keys_[(*top)++] = static_cast<uint16_t>(*i);
  size_t j = skipSpace(p, after, end);
  if (j >= end || p[j] != ':') return false;
  *i = skipSpace(p, j + 1, end);
  return true;
}

bool Validator::validate(const char* p, size_t n) {
  if (n >= kMaxText) return false;
  size_t depth = 0;
  size_t key_top = 0;
  size_t i = skipSpace(p, 0, n);
  for (;;) {
    // A value starts at i.
    if (i >= n) return false;
    const char c = p[i];
    if (c == '{' || c == '[') {
      if (depth == kMaxDepth) return false;
      const bool object = c == '{';
      frames_[depth++] = object ? static_cast<uint8_t>(key_top) : kArray;
      i = skipSpace(p, i + 1, n);
      if (i < n && p[i] == (object ? '}' : ']')) {
        --depth;  // empty
        ++i;
      } else {
        if (object && !readKey(p, &i, n, frames_[depth - 1], &key_top)) return false;
        continue;  // the first value
      }
    } else {
      i = scanScalar(p, i, n);
      if (i == 0) return false;
    }
    // After a value: a comma and the next value, or the end of containers.
    for (;;) {
      i = skipSpace(p, i, n);
      if (depth == 0) return i == n;
      if (i >= n) return false;
      const bool object = frames_[depth - 1] != kArray;
      if (p[i] == ',') {
        i = skipSpace(p, i + 1, n);
        if (object && !readKey(p, &i, n, frames_[depth - 1], &key_top)) return false;
        break;  // the next value
      }
      if (p[i] != (object ? '}' : ']')) return false;
      if (object) key_top = frames_[depth - 1];
      --depth;
      ++i;
    }
  }
}

size_t skipSpace(const char* p, size_t i, size_t end) {
  while (i < end && isSpace(p[i])) ++i;
  return i;
}

Kind kindAt(const char* p, size_t i) {
  switch (p[i]) {
    case '{':
      return Kind::Object;
    case '[':
      return Kind::Array;
    case '"':
      return Kind::String;
    case 't':
      return Kind::True;
    case 'f':
      return Kind::False;
    case 'n':
      return Kind::Null;
    case 'N':
      return Kind::NaN;
    case 'I':
      return Kind::Infinity;
    default:
      break;
  }
  if (p[i] == '-' && p[i + 1] == 'I') return Kind::NegInfinity;
  for (size_t j = i; isDigit(p[j]) || p[j] == '-' || p[j] == '.' || p[j] == 'e' ||
                     p[j] == 'E' || p[j] == '+';
       ++j) {
    if (p[j] == '.' || p[j] == 'e' || p[j] == 'E') return Kind::Float;
  }
  return Kind::Int;
}

size_t valueEnd(const char* p, size_t i, size_t end) {
  const char c = p[i];
  if (c == '"') return stringEnd(p, i);
  if (c == '{' || c == '[') {
    size_t depth = 0;
    while (i < end) {
      const char d = p[i];
      if (d == '"') {
        i = stringEnd(p, i);
        continue;
      }
      if (d == '{' || d == '[') {
        ++depth;
      } else if ((d == '}' || d == ']') && --depth == 0) {
        return i + 1;
      }
      ++i;
    }
    return end;
  }
  while (i < end && !isSpace(p[i]) && p[i] != ',' && p[i] != ']' && p[i] != '}') ++i;
  return i;
}

bool stringIs(const char* p, size_t i, const char* ascii) {
  Units units{p, i + 1};
  uint32_t unit = 0;
  for (; *ascii != '\0'; ++ascii) {
    if (!units.next(&unit) || unit != static_cast<unsigned char>(*ascii)) return false;
  }
  return !units.next(&unit);
}

size_t stringToUtf8(const char* p, size_t i, char* out, size_t cap) {
  if (cap == 0) return 0;
  Units units{p, i + 1};
  size_t n = 0;
  uint32_t cp = 0;
  while (units.next(&cp)) {
    // An escaped high surrogate followed by an escaped low one is one code point.
    if (cp >= 0xD800 && cp <= 0xDBFF && p[units.i] == '\\' && p[units.i + 1] == 'u') {
      const uint32_t low = hex4(p + units.i + 2);
      if (low >= 0xDC00 && low <= 0xDFFF) {
        cp = 0x10000 + ((cp - 0xD800) << 10) + (low - 0xDC00);
        units.i += 6;
      }
    }
    unsigned char bytes[4];
    size_t len = 0;
    if (cp < 0x80) {
      bytes[len++] = static_cast<unsigned char>(cp);
    } else if (cp < 0x800) {
      bytes[len++] = static_cast<unsigned char>(0xC0 | (cp >> 6));
      bytes[len++] = static_cast<unsigned char>(0x80 | (cp & 0x3F));
    } else if (cp < 0x10000) {
      bytes[len++] = static_cast<unsigned char>(0xE0 | (cp >> 12));
      bytes[len++] = static_cast<unsigned char>(0x80 | ((cp >> 6) & 0x3F));
      bytes[len++] = static_cast<unsigned char>(0x80 | (cp & 0x3F));
    } else {
      bytes[len++] = static_cast<unsigned char>(0xF0 | (cp >> 18));
      bytes[len++] = static_cast<unsigned char>(0x80 | ((cp >> 12) & 0x3F));
      bytes[len++] = static_cast<unsigned char>(0x80 | ((cp >> 6) & 0x3F));
      bytes[len++] = static_cast<unsigned char>(0x80 | (cp & 0x3F));
    }
    for (size_t k = 0; k < len && n + 1 < cap; ++k) out[n++] = static_cast<char>(bytes[k]);
  }
  out[n] = '\0';
  return n;
}

bool toInt64(const char* p, size_t i, int64_t* out) {
  const bool negative = p[i] == '-';
  if (negative) ++i;
  const uint64_t limit = negative ? (uint64_t{1} << 63) : (uint64_t{1} << 63) - 1;
  uint64_t magnitude = 0;
  for (; isDigit(p[i]); ++i) {
    const uint64_t digit = static_cast<uint64_t>(p[i] - '0');
    if (magnitude > (limit - digit) / 10) return false;
    magnitude = magnitude * 10 + digit;
  }
  if (negative) {
    *out = magnitude == (uint64_t{1} << 63) ? INT64_MIN : -static_cast<int64_t>(magnitude);
  } else {
    *out = static_cast<int64_t>(magnitude);
  }
  return true;
}

double toDouble(const char* p, size_t i) {
  // The number is followed by a delimiter (',', '}', ']', space or '*'), so
  // strtod stops at its end.
  return strtod(p + i, nullptr);
}

bool MemberReader::next() {
  i_ = skipSpace(p_, i_, end_);
  if (i_ >= end_ || p_[i_] == '}') return false;
  if (p_[i_] == ',') i_ = skipSpace(p_, i_ + 1, end_);
  key_ = i_;
  i_ = skipSpace(p_, stringEnd(p_, i_), end_);  // at ':'
  value_ = skipSpace(p_, i_ + 1, end_);
  i_ = valueEnd(p_, value_, end_);
  return true;
}

bool ElementReader::next() {
  i_ = skipSpace(p_, i_, end_);
  if (i_ >= end_ || p_[i_] == ']') return false;
  if (p_[i_] == ',') i_ = skipSpace(p_, i_ + 1, end_);
  value_ = i_;
  i_ = valueEnd(p_, value_, end_);
  return true;
}

}  // namespace json
}  // namespace protocol
}  // namespace robosim
