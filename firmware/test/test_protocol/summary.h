// One text line per decoder event, written exactly like summarize() in
// tools/make_protocol_vectors.py, so a firmware event can be compared with
// the Python codec's.
#pragma once

#include <stddef.h>

#include <string>

#include "protocol/protocol.h"

namespace testing {

// Printable ASCII as is (but '"' and '\\'), every other byte as \xNN.
std::string escapeBytes(const char* data, size_t length);

// A JSON object (a CONFIGURE_JOINT "motor" or "encoder") the way Python's
// json.dumps(obj, separators=(",", ":")) writes it after json.loads.
std::string canonicalJson(const char* json);

std::string summarize(const robosim::protocol::Json0Decoder& decoder,
                      robosim::protocol::DecodeEvent event);

// Feeds `data` one byte at a time to `decoder` and joins the summaries.
std::string decodeBytewise(robosim::protocol::Json0Decoder& decoder, const char* data,
                           size_t length);

}  // namespace testing
