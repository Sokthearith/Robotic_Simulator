// Protocol v0, device side (P3-T1): `pio test -e native -f test_protocol`.
//
// Set ROBOSIM_REPLIES_FILE=<path> to also append every line the encoder
// produced; `python tools/make_protocol_vectors.py --verify <path>` then
// checks that the Python codec decodes each one unchanged.
#include <stdio.h>
#include <stdlib.h>
#include <unity.h>

#include "tests.h"

namespace {
FILE* replies = nullptr;
}

namespace testing {
void recordReply(const char* line, size_t length) {
  if (replies != nullptr) fwrite(line, 1, length, replies);
}
}  // namespace testing

void setUp() {}
void tearDown() {}

int main() {
  const char* path = getenv("ROBOSIM_REPLIES_FILE");
  if (path != nullptr && path[0] != '\0') replies = fopen(path, "ab");

  UNITY_BEGIN();
  RUN_TEST(test_crc_check_value);
  RUN_TEST(test_crc_matches_python_on_every_vector);
  RUN_TEST(test_512_byte_payload_passes_and_513_is_too_long);
  RUN_TEST(test_one_byte_at_a_time_equals_a_whole_line);
  RUN_TEST(test_a_runaway_line_is_counted_once_then_resyncs);
  RUN_TEST(test_debug_lines_and_line_ends);
  RUN_TEST(test_decoded_fields);
  RUN_TEST(test_driver_settings);
  RUN_TEST(test_a_dropped_line_keeps_s_and_t);
  RUN_TEST(test_a_message_copy_outlives_the_next_line);
  RUN_TEST(test_sequence_counter_wraps);
  RUN_TEST(test_every_doc_example_line_decodes);
  RUN_TEST(test_decoder_matches_python_on_every_vector);
  RUN_TEST(test_whole_lines_decode_like_bytes);
  RUN_TEST(test_one_stream_counts_like_python);
  RUN_TEST(test_format_double_matches_python_repr);
  RUN_TEST(test_encoder_lines_and_sequence_numbers);
  RUN_TEST(test_encoder_refuses_too_long_and_non_finite);
  RUN_TEST(test_capabilities_span_lines);
  RUN_TEST(test_encoder_matches_python_on_every_vector);
  RUN_TEST(test_random_replies_are_valid_lines);
  RUN_TEST(test_set_gains_decoded_fields);
  RUN_TEST(test_capabilities_with_gains_span_lines);
  const int failures = UNITY_END();

  if (replies != nullptr) fclose(replies);
  return failures;
}
