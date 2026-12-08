// Binary protocol v1 (bin1, ADR-0020), device side (P6-T13):
// `pio test -e native -f test_protocol_bin1`.
//
// Set ROBOSIM_BIN1_FRAMES_FILE=<path> to also append every frame the encoder
// built; `python tools/make_protocol_vectors.py --verify-bin1 <path>` then
// checks that the Python codec decodes each one and writes it back unchanged.
#include <stdio.h>
#include <stdlib.h>
#include <unity.h>

#include "tests.h"

namespace {
FILE* frames = nullptr;
}

namespace testing {
void recordFrame(const char* frame, size_t length) {
  if (frames != nullptr) fwrite(frame, 1, length, frames);
}
}  // namespace testing

void setUp() {}
void tearDown() {}

int main() {
  const char* path = getenv("ROBOSIM_BIN1_FRAMES_FILE");
  if (path != nullptr && path[0] != '\0') frames = fopen(path, "ab");

  UNITY_BEGIN();
  RUN_TEST(test_cobs_matches_python_on_every_vector);
  RUN_TEST(test_cobs_in_place_equals_out_of_place);
  RUN_TEST(test_type_ids_match_the_spec);
  RUN_TEST(test_decoder_matches_python_on_every_vector);
  RUN_TEST(test_twins_decode_to_the_v0_message);
  RUN_TEST(test_whole_frames_decode_like_bytes);
  RUN_TEST(test_one_stream_counts_like_python);
  RUN_TEST(test_encoder_matches_python_on_every_vector);
  RUN_TEST(test_set_encoding_lines_decode_in_v0);
  RUN_TEST(test_doc_examples);
  RUN_TEST(test_switching_mid_stream_starts_empty);
  RUN_TEST(test_runaway_block_is_counted_once_then_resyncs);
  RUN_TEST(test_random_bytes_only_drop_and_count);
  RUN_TEST(test_random_replies_are_valid_frames);
  RUN_TEST(test_encoder_refuses_what_python_refuses);
  RUN_TEST(test_dropped_frames_keep_s_and_t);
  RUN_TEST(test_hello_ack_lists_bin1);
  RUN_TEST(test_set_encoding_acks_in_v0_then_speaks_bin1);
  RUN_TEST(test_set_encoding_refused_keeps_v0);
  RUN_TEST(test_set_encoding_json0_goes_back_after_a_bin1_ack);
  RUN_TEST(test_stop_and_estop_in_bin1);
  RUN_TEST(test_stop_goes_first_in_bin1);
  RUN_TEST(test_watchdog_in_bin1_returns_to_v0);
  RUN_TEST(test_new_tcp_client_starts_in_v0);
  RUN_TEST(test_telemetry_frames_in_bin1);
  RUN_TEST(test_bad_frames_answered_like_v0);
  const int failures = UNITY_END();

  if (frames != nullptr) fclose(frames);
  return failures;
}
