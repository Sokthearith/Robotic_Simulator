// The firmware's bin1 codec against the Python codec (bin1.py, cobs.py), on
// the vectors tools/make_protocol_vectors.py exported from it.
#include <stdio.h>
#include <string.h>
#include <unity.h>

#include <string>

#include "../test_protocol/summary.h"
#include "../vectors/protocol_vectors_bin1.h"
#include "tests.h"

using namespace robosim::protocol;

namespace {

constexpr size_t kShowFailures = 10;

// Collects what the encoder writes, and appends it to $ROBOSIM_BIN1_FRAMES_FILE
// so that `make_protocol_vectors.py --verify-bin1` can decode it in Python.
struct EncodeOut {
  std::string bytes;
  void add(Json0Encoder& e, size_t n) {
    if (n == 0) return;
    TEST_ASSERT_EQUAL_size_t(e.length(), n);
    TEST_ASSERT_EQUAL_UINT8(0, static_cast<uint8_t>(e.line()[n - 1]));
    TEST_ASSERT_NULL(memchr(e.line(), 0, n - 1));  // one 0x00: the delimiter
    bytes.append(e.line(), n);
    testing::recordFrame(e.line(), n);
  }
};

const uint8_t* u8(const char* p) { return reinterpret_cast<const uint8_t*>(p); }

}  // namespace

void test_cobs_matches_python_on_every_vector() {
  TEST_ASSERT_GREATER_OR_EQUAL_size_t(150, vectors_bin1::kCobsCount);
  uint8_t out[1100];
  for (size_t i = 0; i < vectors_bin1::kCobsCount; ++i) {
    const vectors_bin1::CobsVector& v = vectors_bin1::kCobs[i];
    TEST_ASSERT_LESS_OR_EQUAL_size_t(sizeof(out), cobsMaxEncodedSize(v.length));
    const size_t n = cobsEncode(u8(v.data), v.length, out);
    TEST_ASSERT_EQUAL_size_t_MESSAGE(v.encoded_length, n, std::to_string(i).c_str());
    if (n > 0) TEST_ASSERT_EQUAL_MEMORY(v.encoded, out, n);
    TEST_ASSERT_LESS_OR_EQUAL_size_t(cobsMaxEncodedSize(v.length), n);
    TEST_ASSERT_NULL(memchr(out, 0, n));
    const long back = cobsDecode(u8(v.encoded), v.encoded_length, out);
    TEST_ASSERT_EQUAL_INT32(static_cast<long>(v.length), back);
    if (v.length > 0) TEST_ASSERT_EQUAL_MEMORY(v.data, out, v.length);
  }
  // Blocks no encoder writes: empty, a 0x00 inside, a code past the end.
  const uint8_t bad[][3] = {{0x00, 0x01, 0x01}, {0x03, 0x01, 0x00}, {0x05, 0x01, 0x02}};
  for (const auto& b : bad) TEST_ASSERT_EQUAL_INT32(-1, cobsDecode(b, 3, out));
  TEST_ASSERT_EQUAL_INT32(-1, cobsDecode(bad[0], 0, out));
}

void test_cobs_in_place_equals_out_of_place() {
  // The encoder writes a frame 3 bytes into its buffer and COBS-encodes it to
  // the start: every vector up to 512 bytes must come out the same.
  size_t checked = 0;
  for (size_t i = 0; i < vectors_bin1::kCobsCount; ++i) {
    const vectors_bin1::CobsVector& v = vectors_bin1::kCobs[i];
    if (v.length > kMaxFrame) continue;
    uint8_t buffer[kMaxFrame + 8];
    const size_t ahead = cobsMaxEncodedSize(v.length) - v.length;
    TEST_ASSERT_LESS_OR_EQUAL_size_t(3, ahead);
    memcpy(buffer + 3, v.data, v.length);
    const size_t n = cobsEncode(buffer + 3, v.length, buffer);
    TEST_ASSERT_EQUAL_size_t(v.encoded_length, n);
    TEST_ASSERT_EQUAL_MEMORY(v.encoded, buffer, n);
    ++checked;
  }
  TEST_ASSERT_GREATER_THAN_size_t(100, checked);
}

void test_type_ids_match_the_spec() {
  TEST_ASSERT_EQUAL_UINT8(vectors_bin1::kVersion, kBin1Version);
  TEST_ASSERT_EQUAL_size_t(vectors_bin1::kMaxFrame, kMaxFrame);
  TEST_ASSERT_EQUAL_size_t(vectors_bin1::kMaxBlock, kMaxBlock);
  TEST_ASSERT_EQUAL_size_t(6, vectors_bin1::kBin1DropReasonCount);
  size_t hosts = 0;
  for (size_t i = 0; i < vectors_bin1::kTypeIdCount; ++i) {
    const vectors_bin1::TypeId& t = vectors_bin1::kTypeIds[i];
    char name[24];
    TEST_ASSERT_TRUE(bin1TypeName(t.id, name, sizeof(name)));
    TEST_ASSERT_EQUAL_STRING(t.name, name);
    HostType type;
    if (t.id < 0x80) {
      TEST_ASSERT_TRUE(hostTypeFromId(t.id, &type));
      TEST_ASSERT_EQUAL_STRING(t.name, hostTypeName(type));
      TEST_ASSERT_EQUAL_UINT8(t.id, bin1TypeId(type));
      TEST_ASSERT_EQUAL(t.fast, isFastHostType(type));
      ++hosts;
    } else {
      TEST_ASSERT_FALSE(hostTypeFromId(t.id, &type));
    }
  }
  TEST_ASSERT_EQUAL_size_t(kHostTypeCount, hosts);
  char name[24];
  for (unsigned id : {0x00u, 0x13u, 0x7Fu, 0x80u, 0x8Bu, 0xFFu}) {  // just past the last ids
    TEST_ASSERT_FALSE(bin1TypeName(static_cast<uint8_t>(id), name, sizeof(name)));
  }
}

void test_decoder_matches_python_on_every_vector() {
  TEST_ASSERT_GREATER_OR_EQUAL_size_t(1000, vectors_bin1::kDecodeCount);
  size_t failures = 0;
  size_t accepted = 0;
  for (size_t i = 0; i < vectors_bin1::kDecodeCount; ++i) {
    const vectors_bin1::DecodeVector& v = vectors_bin1::kDecode[i];
    Bin1Decoder decoder;
    const std::string got = testing::decodeBytewise(decoder, v.data, v.length);
    if (got.rfind("msg ", 0) == 0) ++accepted;
    if (got != v.expected && ++failures <= kShowFailures) {
      printf("bin1 vector %zu: \"%s\"\n  python:   %s\n  firmware: %s\n", i,
             testing::escapeBytes(v.data, v.length).c_str(), v.expected, got.c_str());
    }
  }
  printf("bin1 decode vectors: %zu, accepted %zu, mismatches %zu\n", vectors_bin1::kDecodeCount,
         accepted, failures);
  TEST_ASSERT_EQUAL_size_t(0, failures);
  TEST_ASSERT_EQUAL_size_t(vectors_bin1::kDecodeAccepted, accepted);
}

void test_twins_decode_to_the_v0_message() {
  // The first kTwinCount vectors are the bin1 twins of the v0 decode vectors
  // that are one valid message, with the v0 vector's summary: the same message.
  TEST_ASSERT_GREATER_THAN_size_t(500, vectors_bin1::kTwinCount);
  for (size_t i = 0; i < vectors_bin1::kTwinCount; ++i) {
    const vectors_bin1::DecodeVector& v = vectors_bin1::kDecode[i];
    Bin1Decoder decoder;
    const std::string got = testing::decodeBytewise(decoder, v.data, v.length);
    TEST_ASSERT_EQUAL_STRING_MESSAGE("msg ", got.substr(0, 4).c_str(), v.expected);
    TEST_ASSERT_EQUAL_STRING(v.expected, got.c_str());
  }
}

void test_whole_frames_decode_like_bytes() {
  size_t compared = 0;
  for (size_t i = 0; i < vectors_bin1::kDecodeCount; ++i) {
    const vectors_bin1::DecodeVector& v = vectors_bin1::kDecode[i];
    // One block, ended by the only 0x00.
    if (v.chunk_dependent || v.length < 2 || memchr(v.data, 0, v.length) != v.data + v.length - 1) {
      continue;
    }
    const size_t n = v.length - 1;
    if (n > kMaxBlock) continue;
    uint8_t frame[kMaxBlock + 1];
    const long length = cobsDecode(u8(v.data), n, frame);
    Bin1Decoder decoder;
    std::string got;
    if (length < 0) {
      got = "drop cobs";
    } else {
      const DecodeEvent event = decoder.decodeFrame(frame, static_cast<size_t>(length));
      got = testing::summarize(decoder, event);
    }
    TEST_ASSERT_EQUAL_STRING_MESSAGE(v.expected, got.c_str(),
                                     testing::escapeBytes(v.data, v.length).c_str());
    ++compared;
  }
  TEST_ASSERT_GREATER_THAN_size_t(1000, compared);
}

void test_one_stream_counts_like_python() {
  Bin1Decoder decoder;
  for (size_t i = 0; i < vectors_bin1::kDecodeCount; ++i) {
    const vectors_bin1::DecodeVector& v = vectors_bin1::kDecode[i];
    for (size_t k = 0; k < v.length; ++k) decoder.feed(static_cast<uint8_t>(v.data[k]));
  }
  const DecoderStats& stats = decoder.stats();
  TEST_ASSERT_EQUAL_UINT32(vectors_bin1::kStreamReceived, stats.received);
  // In the order of the header: cobs, length, crc, version, unknown_type, invalid.
  const DropReason order[] = {DropReason::Cobs,    DropReason::Length,      DropReason::Crc,
                              DropReason::Version, DropReason::UnknownType, DropReason::Invalid};
  for (size_t r = 0; r < vectors_bin1::kBin1DropReasonCount; ++r) {
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(vectors_bin1::kStreamDropped[r], stats.droppedFor(order[r]),
                                     dropReasonName(order[r]));
  }
  // The v0-only reasons never happen in bin1.
  for (DropReason r : {DropReason::Framing, DropReason::TooLong, DropReason::Encoding,
                       DropReason::Json}) {
    TEST_ASSERT_EQUAL_UINT32(0, stats.droppedFor(r));
  }
  TEST_ASSERT_EQUAL_UINT32(0, stats.debug);
}

void test_encoder_matches_python_on_every_vector() {
  size_t failures = 0;
  size_t frames = 0;
  const auto* table = vectors_bin1::encodeVectors<Bin1Encoder, EncodeOut>();
  for (size_t i = 0; i < vectors_bin1::kEncodeCount; ++i) {
    const auto& v = table[i];
    EncodeOut out;
    v.run(out);
    for (char c : out.bytes) frames += c == 0;
    if ((out.bytes.size() != v.length || memcmp(out.bytes.data(), v.expected, v.length) != 0) &&
        ++failures <= kShowFailures) {
      printf("bin1 encode vector %zu\n  python:   %s\n  firmware: %s\n", i,
             testing::escapeBytes(v.expected, v.length).c_str(),
             testing::escapeBytes(out.bytes.data(), out.bytes.size()).c_str());
    }
  }
  printf("bin1 encode vectors: %zu (%zu frames), mismatches %zu\n", vectors_bin1::kEncodeCount,
         frames, failures);
  TEST_ASSERT_EQUAL_size_t(0, failures);
  TEST_ASSERT_GREATER_THAN_size_t(200, frames);
}

void test_set_encoding_lines_decode_in_v0() {
  // SET_ENCODING is a v0 message too: the switch itself is sent in v0.
  for (size_t i = 0; i < vectors_bin1::kSetEncodingCount; ++i) {
    const vectors_bin1::LineVector& v = vectors_bin1::kSetEncodingLines[i];
    Json0Decoder decoder;
    const std::string got = testing::decodeBytewise(decoder, v.data, v.length);
    TEST_ASSERT_EQUAL_STRING_MESSAGE(v.expected, got.c_str(), v.data);
  }
}
