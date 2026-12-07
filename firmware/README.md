# 🔩 Firmware: the RoboSimDevice library

> Status: 🟡 **Phase 3.** ✅ Protocol v0, the channel core, the device and
> the PC build (`native_device`) are done and tested on the PC, against the
> same conformance suite as FakeDevice. 🟡 The ESP32 port builds for a
> **placeholder** board; nobody has flashed it yet, and the bench tests
> ([HARDWARE_TESTS.md](../docs/HARDWARE_TESTS.md)) are pending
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
  platformio.ini                  one project, one environment per target
  lib/RoboSimDevice/              the library a board uses
    library.json
    src/RoboSimDevice.h           ✅ the one include for a board port
    src/protocol/                 ✅ protocol v0: CRC, line framing, JSON messages
    src/channel/                  ✅ one motor + encoder + controller + limits + faults
    src/device/                   ✅ the device: answers the host, watchdog, faults, telemetry
    src/sim/                      ✅ a simulated motor and encoder (tests and the PC build)
    src/boards/esp32/             🟡 the ESP32 port: board, step/dir motor, PCNT encoder
  src/
    native_device/                ✅ the device as a PC program on a pseudo-terminal
    esp32_placeholder/            🟡 the device on a generic ESP32 board (placeholder pins)
  test/
    test_protocol/                ✅ Unity tests for protocol/
    test_channel/                 ✅ Unity tests for channel/ and sim/
    test_device/                  ✅ Unity tests for device/: every §5 rule and §6 code
    vectors/protocol_vectors.h    ✅ test cases exported from the Python codec
```

| Folder | What it does | Talks to |
|---|---|---|
| `src/protocol/` | Turns bytes into messages and messages into lines, exactly like the Python codec | nothing else: pure C++ |
| `src/channel/` | `Channel` (and `PidChannel`, which brings its own PID): limits, a trapezoidal trajectory, the PID loop, latched faults, `SET_ZERO`. The interfaces a driver implements: `IMotor`, `IEncoder`, `IController` | a motor and an encoder |
| `src/device/` | `RoboSimDevice`: every message of DEVICE_PROTOCOL §3, STOP first, the watchdog, `FAULT`, the E-stop latch, telemetry. The interfaces a board implements: `ITransport`, `IBoard`; plus `ChannelInfo` and `IDriverSettings` | the channels, the host link, the board |
| `src/sim/` | `SimMotor`, `SimEncoder` and `SimAxis` (all three wired up): the same 20 ms lag plant as FakeDevice | nothing: a motor in software |
| `src/boards/esp32/` | `Esp32Board` (clock, uid, E-stop, the lock, a 1 kHz control task), `StepDirMotor`, `QuadratureEncoder` (PCNT), `ClosedLoopStepperSettings`, `StreamTransport` (Serial) | Arduino-ESP32 and ESP-IDF |
| `src/native_device/` | A `main()` for Linux and macOS: the library with simulated channels on a pseudo-terminal, with FakeDevice's command line and stdin test hooks | your PC |
| `src/esp32_placeholder/` | `setup()` and `loop()` for one closed-loop stepper. `board_config.h` holds every pin and part, each marked `PLACEHOLDER (NEEDS_HUMAN)` | an ESP32 dev board |

The board-independent parts (`protocol/`, `channel/`, `device/`, `sim/`) are
**pure C++17**: no Arduino headers, no heap. That is why everything except the
ESP32 port is built and tested on a PC.

## 🏗️ The three environments

| Environment | What it is | Command | Status |
|---|---|---|---|
| `native` | The unit tests, compiled and run on your PC | `pio test -e native -d firmware` | ✅ |
| `native_device` | The device as a PC program on a pseudo-terminal: the app talks to it as to a real board | `pio run -e native_device -d firmware` | ✅ |
| `esp32_placeholder` | A generic ESP32 dev board, with **placeholder** pins until the real PCB's are known | `pio run -e esp32_placeholder -d firmware` | 🟡 builds, not flashed |

You need [PlatformIO](https://platformio.org/install/cli) (`pip install platformio`
works) and a C++ compiler (`g++` or `clang++`). No board is needed for any of
the three. Run the commands from the repository root.

### 1. `native`: the unit tests

```bash
pio test -e native -d firmware
```

The first run downloads the Unity test framework. Three suites run
(`test_protocol`, `test_channel`, `test_device`), and the last line should say
`N test cases: N succeeded`. The protocol suite also prints how many lines it
compared with Python, for example `decode vectors: 2559, accepted 868, mismatches 0`.

### 2. `native_device`: the device on your PC

Build it, then start it on a new pseudo-terminal (Linux or macOS):

```bash
pio run -e native_device -d firmware
firmware/.pio/build/native_device/program --pty
```

It prints the port to open (for example `/dev/pts/7`) as its first line, then
waits. Options: `--channels N` (1 to 7, default 2) and `--watchdog-ms MS`
(default 250). Its command line is FakeDevice's, so you can use it anywhere
FakeDevice's `--pty` works, the app's *Connect* dialog included. While it
runs, type test hooks into it:

| Type | What happens |
|---|---|
| `fault FOLLOWING_ERROR 0` | channel 0 faults as if the motor stalled (also `ENCODER`, `LIMIT`, `OVERCURRENT`…; `all` for every channel) |
| `estop on` / `estop off` | press or release the E-stop input |
| `stall 1` / `stall 1 off` | channel 1's motor stops following, so a following error builds up |
| `status` | one line: the E-stop and each channel's state |

Stop it with Ctrl-C.

**The conformance suite.** `backend/tests/device_conformance.py` is one set
of device scenarios (handshake, watchdog, STOP first, limits, faults,
telemetry rate…) that runs against FakeDevice *and* this program. Point it at
the binary:

```bash
ROBOSIM_FIRMWARE_BIN=firmware/.pio/build/native_device/program \
  .venv/bin/pytest backend/tests/test_firmware_native.py backend/tests/test_fake_device_conformance.py
```

Without `ROBOSIM_FIRMWARE_BIN`, the firmware half is skipped when the binary
isn't built. CI builds it and sets the variable, so it can't be skipped there.

### 3. `esp32_placeholder`: the ESP32 build

```bash
pio run -e esp32_placeholder -d firmware
```

This **only compiles**. The first run downloads the ESP32 toolchain (a few
hundred MB); the platform is pinned (`espressif32@9.0.0`) so your build and
CI's are the same. CI fails on any compiler warning in `lib/RoboSimDevice` or
the application.

> **Agents and CI never flash a board.** `pio run -t upload` is the project
> owner's step, at the bench, after replacing every
> `PLACEHOLDER (NEEDS_HUMAN)` value in `src/esp32_placeholder/board_config.h`
> and following [HARDWARE_TESTS.md](../docs/HARDWARE_TESTS.md) and
> [SAFETY.md](../docs/SAFETY.md).

## 🔌 Using the library on a board

A board port gives the device four things: drivers for each channel
(`IMotor`, `IEncoder`), a byte link (`ITransport`) and the board itself
(`IBoard`). [HARDWARE_ABSTRACTION.md §6](../docs/HARDWARE_ABSTRACTION.md#6-firmware-library--phase-3)
has the full example and every interface; `src/esp32_placeholder/main.cpp` is
a real one. In short:

```cpp
#include <RoboSimDevice.h>
using namespace robosim;

PidChannel    ch0(motor0, encoder0);                 // your IMotor + IEncoder
RoboSimDevice device("my-arm", "my-board-r1", "0.1.0");

void setup() {
  device.addChannel(ch0, ChannelInfo::defaults());   // what CAPABILITIES reports
  device.begin(transport, board);                    // your ITransport + IBoard
  // start a 1 kHz task that calls device.controlTick(0.001f)
}
void loop() { device.poll(); }                        // as often as possible
```

## 📡 The protocol code (`src/protocol/`)

| File | Does |
|---|---|
| `protocol.h` | The one include: everything below |
| `crc16.h` | CRC-16/CCITT-FALSE (check value `0x29B1`) |
| `framer.h` | `LineFramer`: bytes in, one at a time; whole lines out. Keeps at most 518 bytes and reports a longer line once |
| `decoder.h` | `Json0Decoder`: bytes in, `HostMessage` structs out, or a dropped line with its reason (`crc`, `json`, `invalid`…) and counters |
| `encoder.h` | `Json0Encoder`: `HELLO_ACK`, `CAPABILITIES` (over several lines when needed), `STATUS`, `ACK`/`NACK`, `FEEDBACK`, `TELEMETRY`, `FAULT` to lines, with the sequence number |
| `messages.h` | The message structs and enums |
| `json_scan.h` | A strict JSON reader (internal) |

A sketch of how the protocol code is used on its own (`RoboSimDevice` does this for you):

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

## 🐍 The vectors from Python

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
them and decode them in Python. Both `test_protocol` and `test_device`
**append** to the file, so start with an empty one:

```bash
rm -f /tmp/replies.txt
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
[SAFETY.md](../docs/SAFETY.md) and the bench tests in
[HARDWARE_TESTS.md](../docs/HARDWARE_TESTS.md).
