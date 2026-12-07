// The firmware codec against the Python codec, on the vectors that
// tools/make_protocol_vectors.py exported from it.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unity.h>

#include <string>

#include "../vectors/protocol_vectors.h"
#include "summary.h"
#include "tests.h"

using namespace robosim::protocol;

namespace {

constexpr size_t kShowFailures = 10;

// Collects what the encoder writes, and appends it to $ROBOSIM_REPLIES_FILE
// so that `make_protocol_vectors.py --verify` can decode it in Python.
struct EncodeOut {
  std::string text;
  void add(Json0Encoder& e, size_t n) {
    if (n == 0) return;
    TEST_ASSERT_EQUAL_size_t(e.length(), n);
    TEST_ASSERT_EQUAL_size_t(n, strlen(e.line()));
    text.append(e.line(), n);
    testing::recordReply(e.line(), n);
  }
};

}  // namespace

void test_crc_matches_python_on_every_vector() {
  for (size_t i = 0; i < vectors::kCrcCount; ++i) {
    const vectors::CrcVector& v = vectors::kCrcs[i];
    TEST_ASSERT_EQUAL_HEX16(v.crc, crc16(v.data, v.length));
  }
}

void test_decoder_matches_python_on_every_vector() {
  TEST_ASSERT_GREATER_OR_EQUAL_size_t(1000, vectors::kDecodeCount);
  size_t failures = 0;
  size_t accepted = 0;
  for (size_t i = 0; i < vectors::kDecodeCount; ++i) {
    const vectors::DecodeVector& v = vectors::kDecode[i];
    Json0Decoder decoder;
    const std::string got = testing::decodeBytewise(decoder, v.data, v.length);
    if (got.rfind("msg ", 0) == 0) ++accepted;
    if (got != v.expected && ++failures <= kShowFailures) {
      printf("vector %zu: \"%s\"\n  python:   %s\n  firmware: %s\n", i,
             testing::escapeBytes(v.data, v.length).c_str(), v.expected, got.c_str());
    }
  }
  printf("decode vectors: %zu, accepted %zu, mismatches %zu\n", vectors::kDecodeCount, accepted,
         failures);
  TEST_ASSERT_EQUAL_size_t(0, failures);
  TEST_ASSERT_EQUAL_size_t(vectors::kDecodeAccepted, accepted);
}

void test_whole_lines_decode_like_bytes() {
  size_t compared = 0;
  for (size_t i = 0; i < vectors::kDecodeCount; ++i) {
    const vectors::DecodeVector& v = vectors::kDecode[i];
    // Single lines only (one '\n', at the end).
    if (v.chunk_dependent || memchr(v.data, '\n', v.length) != v.data + v.length - 1) continue;
    Json0Decoder decoder;
    const DecodeEvent event = decoder.decodeLine(v.data, v.length - 1);
    TEST_ASSERT_EQUAL_STRING_MESSAGE(v.expected, testing::summarize(decoder, event).c_str(),
                                     testing::escapeBytes(v.data, v.length).c_str());
    ++compared;
  }
  TEST_ASSERT_GREATER_THAN_size_t(1000, compared);
}

void test_one_stream_counts_like_python() {
  Json0Decoder decoder;
  for (size_t i = 0; i < vectors::kDecodeCount; ++i) {
    const vectors::DecodeVector& v = vectors::kDecode[i];
    for (size_t k = 0; k < v.length; ++k) decoder.feed(static_cast<uint8_t>(v.data[k]));
  }
  const DecoderStats& stats = decoder.stats();
  TEST_ASSERT_EQUAL_UINT32(vectors::kStreamReceived, stats.received);
  TEST_ASSERT_EQUAL_UINT32(vectors::kStreamDebug, stats.debug);
  for (size_t r = 0; r < kDropReasonCount; ++r) {
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(vectors::kStreamDropped[r], stats.dropped[r],
                                     dropReasonName(static_cast<DropReason>(r)));
  }
}

void test_every_doc_example_line_decodes() {
  TEST_ASSERT_GREATER_OR_EQUAL_size_t(6, vectors::kDocHostCount);
  for (size_t i = 0; i < vectors::kDocHostCount; ++i) {
    const char* line = vectors::kDocHostLines[i];
    Json0Decoder decoder;
    const std::string got = testing::decodeBytewise(decoder, line, strlen(line));
    TEST_ASSERT_EQUAL_STRING_MESSAGE("msg ", got.substr(0, 4).c_str(), line);
  }
  // The device lines (and the §4 CAPABILITIES block) are encoder vectors:
  // the encoder must write them byte for byte.
  size_t doc = 0;
  const auto* table = vectors::encodeVectors<EncodeOut>();
  for (size_t i = 0; i < vectors::kEncodeCount; ++i) {
    if (!table[i].from_doc) continue;
    EncodeOut out;
    table[i].run(out);
    TEST_ASSERT_EQUAL_STRING(table[i].expected, out.text.c_str());
    ++doc;
  }
  TEST_ASSERT_GREATER_OR_EQUAL_size_t(4, doc);
}

void test_encoder_matches_python_on_every_vector() {
  size_t failures = 0;
  size_t lines = 0;
  const auto* table = vectors::encodeVectors<EncodeOut>();
  for (size_t i = 0; i < vectors::kEncodeCount; ++i) {
    const auto& v = table[i];
    EncodeOut out;
    v.run(out);
    for (char c : out.text) lines += c == '\n';
    if ((out.text.size() != v.length || memcmp(out.text.data(), v.expected, v.length) != 0) &&
        ++failures <= kShowFailures) {
      printf("encode vector %zu\n  python:   %s  firmware: %s\n", i, v.expected,
             out.text.c_str());
    }
  }
  printf("encode vectors: %zu (%zu lines), mismatches %zu\n", vectors::kEncodeCount, lines,
         failures);
  TEST_ASSERT_EQUAL_size_t(0, failures);
}

void test_format_double_matches_python_repr() {
  size_t failures = 0;
  for (size_t i = 0; i < vectors::kFloatCount; ++i) {
    const vectors::FloatVector& v = vectors::kFloats[i];
    double x = 0;
    memcpy(&x, &v.bits, sizeof(x));
    char text[kMaxNumberText];
    formatDouble(x, text);
    if (strcmp(text, v.repr) != 0 && ++failures <= kShowFailures) {
      printf("double %016llx: python %s, firmware %s\n", static_cast<unsigned long long>(v.bits),
             v.repr, text);
    }
  }
  printf("doubles: %zu, mismatches %zu\n", vectors::kFloatCount, failures);
  TEST_ASSERT_EQUAL_size_t(0, failures);
}
