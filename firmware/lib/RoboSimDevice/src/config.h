// RoboSimDevice compile-time sizes (HARDWARE_ABSTRACTION.md §6, "Memory settings").
//
// Every size the library reserves RAM for is set here, once. The defaults fit
// a 32-bit board (ESP32, STM32, RP2040) and the PC build. A small board
// overrides them with -D in its platformio.ini env, for example the Arduino
// Mega 2560 (8 KB of RAM):
//
//     build_flags = -D ROBOSIM_RX_QUEUE_DEPTH=4 -D ROBOSIM_MAX_CHANNELS=2
//
// What each one costs (sizes from a 32-bit build; doubles are 4 bytes on AVR,
// so its structs are a little smaller):
//
//   ROBOSIM_RX_QUEUE_DEPTH        × ~520 B   messages waiting for poll() (a HostMessage each)
//   ROBOSIM_MAX_CHANNELS          × ~100 B   channel table and CAPABILITIES rows
//   ROBOSIM_MAX_TELEMETRY_FIELDS  the telemetry buffer: channels × fields × sizeof(double)
//
// The protocol itself has fixed sizes that don't change with these: a line
// holds at most 512 bytes of JSON (DEVICE_PROTOCOL.md §2), so the decoder
// (~1.9 KB) and the encoder (~0.5 KB) are the same on every board.
#pragma once

#include <stddef.h>

/// Messages the device keeps between two poll() calls. STOP never waits in it
/// (§5). A smaller queue still keeps STOP ahead of the messages queued with
/// it; only a burst of more than this many messages in one poll() gets its
/// oldest handled before a STOP that comes after them.
#ifndef ROBOSIM_RX_QUEUE_DEPTH
#define ROBOSIM_RX_QUEUE_DEPTH 64
#endif

/// Channels the device can hold. STATUS and TELEMETRY must fit one 512-byte
/// line (§5), which allows at most 7; addChannel() checks the real fit.
#ifndef ROBOSIM_MAX_CHANNELS
#define ROBOSIM_MAX_CHANNELS 7
#endif

/// SET_TELEMETRY `fields` entries kept (repeats allowed); more → NACK CONFIG.
/// The telemetry buffer holds ROBOSIM_MAX_CHANNELS × this many values.
#ifndef ROBOSIM_MAX_TELEMETRY_FIELDS
#define ROBOSIM_MAX_TELEMETRY_FIELDS 16
#endif

/// Phase 7 (ADR-0025): a second (joint) encoder per channel: CONFIGURE_JOINT's
/// `encoder2` and `pid_source`, the telemetry field `pos2`, CAPABILITIES'
/// `encoder2` and the feature "dual_encoder". On by default; off on the
/// Arduino Mega (platformio.ini), whose RAM budget has no room for it.
#ifndef ROBOSIM_DUAL_ENCODER
#define ROBOSIM_DUAL_ENCODER 1
#endif

/// Phase 7 (ADR-0029): TEST_MOVE, the bounded open-loop direction test, its
/// TEST_MOVE_DONE and CONFIGURE_JOINT's `test_move_max`. The device answers
/// it when its `features` list "test_move" (RoboSimDevice::setFeatures). On
/// by default; off on the Arduino Mega (its RAM budget), which then answers
/// TEST_MOVE with NACK UNKNOWN_TYPE.
#ifndef ROBOSIM_TEST_MOVE
#define ROBOSIM_TEST_MOVE 1
#endif

/// Phase 7 (ADR-0027): GET_GAINS → GAINS, the channel's live gains. Answered
/// when `features` lists "get_gains". On by default; off on the Arduino Mega.
#ifndef ROBOSIM_GET_GAINS
#define ROBOSIM_GET_GAINS 1
#endif

/// Keep the NACK and FAULT texts (about 1 KB) in flash. Only for AVR, where
/// avr-gcc otherwise copies every string literal into RAM at start-up; the
/// texts on the wire are the same either way. On by default there.
#ifndef ROBOSIM_TEXTS_IN_FLASH
#if defined(__AVR__)
#define ROBOSIM_TEXTS_IN_FLASH 1
#else
#define ROBOSIM_TEXTS_IN_FLASH 0
#endif
#endif
#if ROBOSIM_TEXTS_IN_FLASH && !defined(__AVR__)
#error "ROBOSIM_TEXTS_IN_FLASH needs AVR (avr/pgmspace.h)"
#endif

namespace robosim {
namespace config {

constexpr size_t kRxQueueDepth = ROBOSIM_RX_QUEUE_DEPTH;
constexpr size_t kMaxChannels = ROBOSIM_MAX_CHANNELS;
constexpr size_t kMaxTelemetryFields = ROBOSIM_MAX_TELEMETRY_FIELDS;
/// The telemetry buffer, in values (one row per channel).
constexpr size_t kTelemetryBufferValues = kMaxChannels * kMaxTelemetryFields;

static_assert(kRxQueueDepth >= 1 && kRxQueueDepth <= 255,
              "ROBOSIM_RX_QUEUE_DEPTH must be 1 to 255");
static_assert(kMaxChannels >= 1 && kMaxChannels <= 7,
              "ROBOSIM_MAX_CHANNELS must be 1 to 7: STATUS and TELEMETRY for more "
              "channels don't fit one 512-byte line (DEVICE_PROTOCOL.md §5)");
static_assert(kMaxTelemetryFields >= 5 && kMaxTelemetryFields <= 96,
              "ROBOSIM_MAX_TELEMETRY_FIELDS must be 5 (every field once) to 96 "
              "(the most one SET_TELEMETRY line can list)");

}  // namespace config
}  // namespace robosim
