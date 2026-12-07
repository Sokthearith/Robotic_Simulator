# 🔩 Firmware: the RoboSimDevice library

> Status: 🟡 **Phase 3, in progress.** ✅ Protocol v0 (P3-T1) is done and
> tested on the PC. 📋 Channels and the simulated motor (P3-T2), the device
> loop (P3-T3), the PC build (P3-T4) and the ESP32 port (P3-T5) are next
> ([the plan](../docs/PLAN-phase-3.md)).

This folder holds the code that runs **on the microcontroller** of a robot:
the other end of the USB cable from the Robotic_Simulator app. It reads the
app's commands (move joint 0 to 1.57 rad, stop, send me telemetry…), runs the
motors in real time, and reports back.

Everything the device and the app say to each other is described in
[DEVICE_PROTOCOL.md](../docs/DEVICE_PROTOCOL.md). In short, one message per
line, JSON with a checksum:

```
{"v":0,"s":17,"t":"SET_POSITION","ch":0,"pos":1.5708}*73F9
```

## 🧭 What's in here

```
firmware/
  platformio.ini                one project, one environment per target
  lib/RoboSimDevice/            the library a board uses
    library.json
    src/protocol/               ✅ protocol v0: CRC, line framing, JSON messages
  test/
    test_protocol/              ✅ Unity tests for protocol/
    vectors/protocol_vectors.h  ✅ test cases exported from the Python codec
```

| Environment | What it is | Status |
|---|---|---|
| `native` | The unit tests, compiled and run on your PC | ✅ works |
| `native_device` | The library as a PC program on a pseudo-terminal, so the app can talk to it without hardware | 📋 P3-T4 |
| `esp32_placeholder` | A generic ESP32 dev board, with **placeholder** pins until the real PCB's are known | 📋 P3-T5 |

### `src/protocol/`: protocol v0, device side

| File | Does |
|---|---|
| `protocol.h` | The one include: everything below |
| `crc16.h` | CRC-16/CCITT-FALSE (check value `0x29B1`) |
| `framer.h` | `LineFramer`: bytes in, one at a time; whole lines out. Keeps at most 518 bytes and reports a longer line once |
| `decoder.h` | `Json0Decoder`: bytes in, `HostMessage` structs out, or a dropped line with its reason (`crc`, `json`, `invalid`…) and counters |
| `encoder.h` | `Json0Encoder`: `HELLO_ACK`, `CAPABILITIES` (over several lines when needed), `STATUS`, `ACK`/`NACK`, `FEEDBACK`, `TELEMETRY`, `FAULT` to lines, with the sequence number |
| `messages.h` | The message structs and enums |
| `json_scan.h` | A strict JSON reader (internal) |

A sketch of how a device uses it (the real loop arrives in P3-T3):

```cpp
#include <protocol/protocol.h>
using namespace robosim::protocol;

Json0Decoder decoder;
Json0Encoder encoder;

void onByte(uint8_t byte) {
  switch (decoder.feed(byte)) {
    case DecodeEvent::Message: {
      const HostMessage& m = decoder.message();   // e.g. m.type == HostType::SetPosition
      if (encoder.ack(m.s)) send(encoder.line(), encoder.length());
      break;
    }
    case DecodeEvent::Dropped:                     // dropped().reason says why
    case DecodeEvent::Debug:
    case DecodeEvent::None:
      break;
  }
}
```

**Good to know**

- **No heap.** Every buffer is inside the decoder (about 2 KB) and the
  encoder (about 0.5 KB). A `HostMessage` is a plain value: copy it into a
  queue and it stays valid. The one exception is the C library: `strtod` and
  `snprintf` may use a little memory of their own the first time they meet a
  long number.
- **Pure C++17.** No Arduino headers, so the protocol code builds and is
  tested on a PC.
- **Units on the wire are SI at the actuator:** rad, rad/s, A, s. The
  firmware never knows the robot's shape; the app converts joint values for
  it.
- **The Python codec is the reference.** The firmware accepts exactly the
  lines the Python codec (`backend/src/robotic_simulator/hardware/protocol/`)
  accepts, drops the rest for the same reason, and writes replies byte for
  byte like it. The tests check this on thousands of lines.
- **Why not ArduinoJson?** Its number parser isn't correctly rounded (a
  value can come out one bit off Python's), it accepts things JSON doesn't
  (`'single quotes'`, unquoted keys), and it keeps the last of two duplicate
  keys. Matching the Python codec needed a strict reader anyway, so the
  library has its own small one (`json_scan.h`) and no dependency.

## ▶️ Run the tests

You need [PlatformIO](https://platformio.org/install/cli) (`pip install platformio`
works) and a C++ compiler (`g++` or `clang++`). No board is needed.

From the repository root:

```bash
pio test -e native -d firmware
```

The first run downloads the Unity test framework. You should see
`21 test cases: 21 succeeded`. The test output also prints how many
lines it compared with Python, for example
`decode vectors: 2559, accepted 868, mismatches 0`.

### The vectors from Python

`test/vectors/protocol_vectors.h` is **generated**: don't edit it by hand.
`tools/make_protocol_vectors.py` feeds the Python codec thousands of lines
(every message type, every receiving rule, bit flips, 512 and 513-byte lines,
every example line in DEVICE_PROTOCOL.md, random edits) and writes down what
it decided. After changing the Python codec or DEVICE_PROTOCOL.md, regenerate
it (with the backend's virtual environment, see
[DEVELOPMENT.md](../docs/DEVELOPMENT.md)):

```bash
.venv/bin/python tools/make_protocol_vectors.py
```

To check that Python reads every line the firmware writes, let the tests save
them and decode them in Python:

```bash
ROBOSIM_REPLIES_FILE=/tmp/replies.txt pio test -e native -d firmware
```

```bash
.venv/bin/python tools/make_protocol_vectors.py --verify /tmp/replies.txt
```

CI runs all three steps (the `firmware` job in `.github/workflows/ci.yml`),
and fails if the committed vectors are stale.

## 🛟 Safety

Nothing in this folder is flashed to a board or moves a motor by itself.
Before any firmware drives real hardware, follow
[SAFETY.md](../docs/SAFETY.md).
