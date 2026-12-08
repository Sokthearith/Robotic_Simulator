// Device protocol v0 (docs/DEVICE_PROTOCOL.md), device side: one include.
//
//   Json0Decoder  bytes -> host messages (framing, CRC, JSON, receiving rules)
//   Json0Encoder  device messages -> lines
//   crc16()       CRC-16/CCITT-FALSE
//   bin1.h        binary protocol v1 (ADR-0020): both speak it after setEncoding()
//   cobs.h        COBS, the framing of bin1
//
// Pure C++17, no Arduino headers and no heap, so it runs in `pio test -e native`.
#pragma once

#include "protocol/bin1.h"
#include "protocol/cobs.h"
#include "protocol/crc16.h"
#include "protocol/decoder.h"
#include "protocol/encoder.h"
#include "protocol/framer.h"
#include "protocol/messages.h"
