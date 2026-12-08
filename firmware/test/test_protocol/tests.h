// The tests of test_protocol, run by test_main.cpp.
#pragma once

#include <stddef.h>

namespace testing {
// Appends an encoded line to $ROBOSIM_REPLIES_FILE, when it is set, for
// `python tools/make_protocol_vectors.py --verify FILE`.
void recordReply(const char* line, size_t length);
}  // namespace testing

// test_vectors.cpp: the firmware against the Python codec
void test_crc_matches_python_on_every_vector();
void test_decoder_matches_python_on_every_vector();
void test_whole_lines_decode_like_bytes();
void test_one_stream_counts_like_python();
void test_every_doc_example_line_decodes();
void test_encoder_matches_python_on_every_vector();
void test_format_double_matches_python_repr();

// test_codec.cpp: the codec on its own
void test_crc_check_value();
void test_512_byte_payload_passes_and_513_is_too_long();
void test_one_byte_at_a_time_equals_a_whole_line();
void test_a_runaway_line_is_counted_once_then_resyncs();
void test_debug_lines_and_line_ends();
void test_decoded_fields();
void test_driver_settings();
void test_a_dropped_line_keeps_s_and_t();
void test_a_message_copy_outlives_the_next_line();
void test_sequence_counter_wraps();
void test_encoder_lines_and_sequence_numbers();
void test_encoder_refuses_too_long_and_non_finite();
void test_capabilities_span_lines();
void test_random_replies_are_valid_lines();
void test_set_gains_decoded_fields();
void test_capabilities_with_gains_span_lines();
