// The tests of test_protocol_bin1 (binary protocol v1, ADR-0020), run by test_main.cpp.
#pragma once

#include <stddef.h>

namespace testing {
// Appends an encoded bin1 frame to $ROBOSIM_BIN1_FRAMES_FILE, when it is set,
// for `python tools/make_protocol_vectors.py --verify-bin1 FILE`.
void recordFrame(const char* frame, size_t length);
}  // namespace testing

// test_vectors_bin1.cpp: the firmware against the Python codec
void test_cobs_matches_python_on_every_vector();
void test_cobs_in_place_equals_out_of_place();
void test_type_ids_match_the_spec();
void test_decoder_matches_python_on_every_vector();
void test_twins_decode_to_the_v0_message();
void test_whole_frames_decode_like_bytes();
void test_one_stream_counts_like_python();
void test_encoder_matches_python_on_every_vector();
void test_set_encoding_lines_decode_in_v0();

// test_codec_bin1.cpp: the codec on its own
void test_doc_examples();
void test_switching_mid_stream_starts_empty();
void test_runaway_block_is_counted_once_then_resyncs();
void test_random_bytes_only_drop_and_count();
void test_random_replies_are_valid_frames();
void test_encoder_refuses_what_python_refuses();
void test_dropped_frames_keep_s_and_t();

// test_device_bin1.cpp: RoboSimDevice in bin1
void test_hello_ack_lists_bin1();
void test_set_encoding_acks_in_v0_then_speaks_bin1();
void test_set_encoding_refused_keeps_v0();
void test_set_encoding_json0_goes_back_after_a_bin1_ack();
void test_stop_and_estop_in_bin1();
void test_stop_goes_first_in_bin1();
void test_watchdog_in_bin1_returns_to_v0();
void test_new_tcp_client_starts_in_v0();
void test_telemetry_frames_in_bin1();
void test_bad_frames_answered_like_v0();
