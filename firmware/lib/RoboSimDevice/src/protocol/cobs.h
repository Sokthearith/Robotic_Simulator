// COBS: Consistent Overhead Byte Stuffing (Cheshire and Baker, 1999), for
// binary protocol v1 (bin1, ADR-0020, DEVICE_PROTOCOL.md §8).
//
// COBS rewrites a block of bytes so it contains no 0x00; a 0x00 then ends each
// frame on the wire. The overhead is one byte, plus one per 254 bytes of data,
// so a bin1 frame of at most 512 bytes grows by at most 3.
//
//     11 00 22  ->  02 11 02 22
//
// Each piece of the data up to a 0x00 (or 254 non-zero bytes) is written as a
// code byte, len(piece) + 1, then the piece. A code below 0xFF stands for its
// piece and a 0x00, except at the very end; 0xFF stands for 254 bytes and no
// 0x00. Data that ends with a full run of 254 non-zero bytes ends with that
// run: no code byte after it. The same as backend/.../hardware/protocol/cobs.py,
// checked on the same vectors (firmware/test/test_protocol_bin1).
//
// Receiving is done one byte at a time inside the decoder (protocol/decoder.h),
// straight into its frame buffer; cobsDecode() is the same rule on a whole block.
// No heap, no Arduino headers.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace robosim {
namespace protocol {

/// Non-zero bytes one code byte can cover.
constexpr size_t kCobsMaxRun = 254;

/// The longest cobsEncode() output for `n` bytes of data (no 0x00 delimiter).
constexpr size_t cobsMaxEncodedSize(size_t n) { return n + n / kCobsMaxRun + 1; }

/// Writes `data` (n bytes) COBS-encoded to `out` and returns the length (no
/// 0x00 delimiter; the result contains no 0x00). `out` needs
/// cobsMaxEncodedSize(n) bytes. It may overlap `data` when `out` starts at
/// least cobsMaxEncodedSize(n) - n bytes before `data` (in place, as the
/// encoder does): every byte is read before anything is written over it.
size_t cobsEncode(const uint8_t* data, size_t n, uint8_t* out);

/// Decodes one block (without its 0x00) into `out` (at least `n` bytes) and
/// returns the length, or -1 when the block isn't valid COBS: a 0x00 inside
/// it, or a code byte that runs past its end. An empty block is invalid too.
long cobsDecode(const uint8_t* block, size_t n, uint8_t* out);

}  // namespace protocol
}  // namespace robosim
