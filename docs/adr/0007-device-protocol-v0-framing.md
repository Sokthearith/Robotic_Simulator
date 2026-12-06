# ADR-0007: Device protocol v0 uses JSON lines with CRC-16, with a binary v1 later

- **Status:** Proposed (to be confirmed at the start of Phase 2)
- **Date:** 2026-12-06

## Context
The spec allows JSON at first for debugging, but needs robust framing,
checksums, timeouts, acknowledgements and a path to a compact binary format.
The first target is an ESP32 over USB serial (115200–921600 baud). Developers
should be able to watch traffic in a plain serial monitor.

## Options considered
1. **Plain newline-delimited JSON.** Readable, but no corruption detection.
2. **JSON line + CRC suffix**, in the NMEA style: `{…}*A3F1\n`. Still readable,
   detects corruption, trivial to implement on an MCU.
3. **Binary from day one** (COBS + packed structs or CBOR + CRC). Compact and
   fast, but needs tooling to debug.

## Decision (proposed)
Option 2 for protocol **v0**, with the message *model* (types, fields, units,
sequence numbers, ACK/NACK) defined independently of the encoding. A binary
**v1** encoding (COBS framing + CBOR or packed structs + CRC-16) can then be
added later without changing message semantics. The device declares which
encodings it supports in `HELLO`. Details are in
[DEVICE_PROTOCOL.md](../DEVICE_PROTOCOL.md).

## Consequences
- **Bandwidth:** a 6-channel telemetry frame is about 200–300 bytes in v0.
  At 921600 baud that allows roughly 300 frames/s, enough for Phases 3–4.
  Phase 5 high-rate logging may need v1.
- **Firmware memory:** it needs a small JSON parser (e.g. ArduinoJson), which
  is fine on ESP32, STM32 and RP2040, but tight on an ATmega328 (classic
  Arduino Uno). The Uno may need v1 or a reduced message set.

## Revisit if
Telemetry rates or 8-bit targets require binary earlier.
