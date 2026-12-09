# 🔩 Firmware: the RoboSimDevice library

> Status: 🟡 **Phase 3.** ✅ Protocol v0, the channel core, the device and
> the PC build (`native_device`) are done and tested on the PC, against the
> same conformance suite as FakeDevice. 🟡 The ESP32 port builds for a
> **placeholder** board; nobody has flashed it yet, and the bench tests
> ([HARDWARE_TESTS.md](../docs/HARDWARE_TESTS.md)) are pending
> (the Phase 3 plan).
>
> **Phase 4:** ✅ TCP transports (`native_device --tcp`, and
> `TcpServerTransport` for Arduino Wi-Fi boards); the memory sizes are
> settings in [`config.h`](lib/RoboSimDevice/src/config.h), so the library
> also fits 8-bit AVR. 🟡 Ports for the ESP32 over Wi-Fi, an STM32
> Nucleo-F446RE, a Raspberry Pi Pico and an Arduino Mega 2560 build in CI with
> example wiring; nobody has flashed them yet.
>
>
> **Phase 6:** ✅ binary protocol v1 (`bin1`, [ADR-0020](../docs/adr/0020-binary-protocol-v1.md)),
> compiled in by the `ROBOSIM_BIN1` flag (on in every env) and tested on the
> PC: the native tests against the Python vectors, and the conformance suite
> in `bin1` on `native_device` over pty and TCP. 🟡 On a real board: bench
> test HT-22 ([see below](#-binary-protocol-v1-bin1)).
>
> **The owner's bench** is an ESP32 → CAN → MKS ODrive Mini
> ([docs/boards/esp32-can-odrive.md](../docs/boards/esp32-can-odrive.md)): its
> driver comes in Phase 5.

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
    src/config.h                  ✅ memory settings: queue depth, channels, telemetry buffer
    src/compat.h                  ✅ the few math helpers, so it builds without a C++ library (AVR)
    src/protocol/                 ✅ protocol v0: CRC, line framing, JSON messages; ✅ bin1: COBS frames
    src/channel/                  ✅ one motor + encoder + controller + limits + faults
    src/device/                   ✅ the device: answers the host, watchdog, faults, telemetry
    src/sim/                      ✅ a simulated motor and encoder (tests and the PC build)
    src/transport/                ✅ TCP: TcpServerTransport (Arduino Wi-Fi), PosixTcpTransport (PC)
    src/boards/esp32/             🟡 the ESP32 port: board, step/dir motor, PCNT encoder
    src/boards/stm32/             🟡 the STM32 port: board, timer step/dir motor, timer encoder
    src/boards/rp2040/            🟡 the RP2040 port: board (core 1), PIO step motor and encoder
    src/boards/arduino/           🟡 plain Arduino: board (Timer1), H-bridge DC motor, interrupt encoder
  src/
    native_device/                ✅ the device as a PC program on a pseudo-terminal or TCP
    esp32_placeholder/            🟡 the device on a generic ESP32 board (placeholder pins; USB or Wi-Fi)
    stm32_nucleo_f446re/          🟡 STM32 Nucleo-F446RE, example wiring
    rp2040_pico/                  🟡 Raspberry Pi Pico, example wiring
    arduino_mega2560/             🟡 Arduino Mega 2560, example wiring, reduced settings
    avr_check/                    ✅ compile-only check: the library fits an Arduino Mega
  test/
    test_protocol/                ✅ Unity tests for protocol/
    test_channel/                 ✅ Unity tests for channel/ and sim/
    test_device/                  ✅ Unity tests for device/: every §5 rule and §6 code
    test_transport/               ✅ Unity tests for the TCP transports
    test_protocol_bin1/           ✅ Unity tests for bin1: codec, vectors, the device switching
    vectors/protocol_vectors.h    ✅ test cases exported from the Python codec
    vectors/protocol_vectors_bin1.h ✅ the same for bin1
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
| `src/avr_check/` | A sketch that is only compiled, never flashed: two simulated channels on the Mega's settings, to prove the library builds and fits in 8 KB of RAM | nothing |

The board-independent parts (`protocol/`, `channel/`, `device/`, `sim/`) are
**pure C++17**: no Arduino headers, no heap, and not even the C++ standard
library (only the C headers, `<math.h>`, `<stdint.h>`…), because the Arduino
Mega's compiler doesn't have one. That is why everything except the board
ports is built and tested on a PC, and why the same code builds for an 8-bit
AVR.

## 🏗️ The environments

An *environment* is one build target in `platformio.ini`. Each board env
builds only its own folder, `src/<env>/`.

| Environment | What it is | Command | Status |
|---|---|---|---|
| `native` | The unit tests, compiled and run on your PC | `pio test -e native -d firmware` | ✅ |
| `native_device` | The device as a PC program on a pseudo-terminal: the app talks to it as to a real board | `pio run -e native_device -d firmware` | ✅ |
| `esp32_placeholder` | A generic ESP32 dev board, with **placeholder** pins until the real PCB's are known | `pio run -e esp32_placeholder -d firmware` | 🟡 builds, not flashed |
| `avr_check` | The library and two simulated channels on an Arduino Mega's settings: proves it compiles and fits on AVR | `pio run -e avr_check -d firmware` | ✅ compile only, never flashed |
| `esp32_placeholder_wifi` | The ESP32 app over Wi-Fi: `src/esp32_placeholder/` with `ROBOSIM_WIFI=1`, protocol v0 on TCP port 5757. Copy `wifi_secrets.example.h` to `wifi_secrets.h` (git-ignored) with your network first | `pio run -e esp32_placeholder_wifi -d firmware` | 🟡 builds, not flashed |
| `stm32_nucleo_f446re` | STM32 Nucleo-F446RE, example wiring ([page](../docs/boards/stm32-nucleo-f446re.md)) | `pio run -e stm32_nucleo_f446re -d firmware` | 🟡 builds, not flashed |
| `rp2040_pico` | Raspberry Pi Pico, example wiring ([page](../docs/boards/rp2040-pico.md)) | `pio run -e rp2040_pico -d firmware` | 🟡 builds, not flashed |
| `arduino_mega2560` | Arduino Mega 2560, example wiring, reduced settings ([page](../docs/boards/arduino-mega2560.md)) | `pio run -e arduino_mega2560 -d firmware` | 🟡 builds, not flashed |

An env whose `src/<env>/` folder doesn't exist yet has nothing to build:
`pio run` fails for it, and CI skips it. Every platform is **pinned** (a
version, or a git commit for the RP2040 one), so your build and CI's are the
same.

You need [PlatformIO](https://platformio.org/install/cli) (`pip install platformio`
works) and a C++ compiler (`g++` or `clang++`). No board is needed for any of
them. Run the commands from the repository root. The first build of a board
env downloads its toolchain (tens to hundreds of MB).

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
waits. With `--tcp [HOST:]PORT` instead of `--pty` it listens on TCP, like a
Wi-Fi board (one client at a time; a second one gets `# busy`). Options: `--channels N` (1 to 7, default 2) and `--watchdog-ms MS`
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

**Phase 7 options.** Without them the program is exactly the device it has
always been (`features` `["set_zero"]`).

| Option | What changes |
|---|---|
| `--phase7` | `features` gain `get_gains` and `test_move` (the device adds `pid_tuning` and `dual_encoder`); every simulated channel has live PID gains and a joint encoder (`encoder2`: `quadrature`, `as5047_spi`, `as5600`; telemetry field `pos2`) |
| `--servo CH` | channel `CH` is an RC servo (`rc_servo` + `commanded`, position control only); repeatable; implies `--phase7` |
| `--encoder-only CH` | channel `CH` has no motor (`none`): `ENABLE` and motion are `NACK NO_MOTOR`; repeatable; implies `--phase7` |

One more stdin line, left out of `help` (its text is FakeDevice's):
`turn 2 0.5` turns disabled channel 2's shaft by 0.5 rad by hand, as you would
turn an encoder-only joint. The Phase 7 checks run on
`--phase7 --encoder-only 2 --servo 3 --channels 4`
(`backend/tests/test_firmware_p7.py`).

**The conformance checks.** The device checks (handshake, watchdog, STOP
first, limits, faults, telemetry rate…) live in
`backend/src/robotic_simulator/conformance/` and run against FakeDevice *and*
this program. As a user, run the tool
([CONFORMANCE.md](../docs/CONFORMANCE.md)):

```bash
robotic-simulator conformance --spawn firmware/.pio/build/native_device/program --level motion --allow-motion
```

The pytest wrappers run every check at both levels, over a pseudo-terminal
and TCP. Point them at the binary:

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

### 4. `avr_check` and the other board envs

```bash
pio run -e avr_check -d firmware
```

This only compiles, like the ESP32 build. The last lines print how much
memory the program uses, for example:

```
RAM:   [=======   ]  72.8% (used 5963 bytes from 8192 bytes)
Flash: [==        ]  17.2% (used 43686 bytes from 253952 bytes)
```

*RAM* here is everything with a fixed place in memory; what is left over is
for the stack. On the Mega the budget is **75 %**, and CI checks it. The
other board envs (`stm32_nucleo_f446re`, `rp2040_pico`, `arduino_mega2560`,
`esp32_placeholder_wifi`) build the same way; each prints its RAM and flash.
`.github/workflows/firmware-ports.yml` builds each of them, prints RAM and
flash, and fails on any compiler warning in `lib/RoboSimDevice` or the env's
own code.

## 📏 Memory settings (`config.h`)

The library never allocates memory while it runs: every buffer is a fixed
size, chosen when it is compiled. The sizes are in
[`lib/RoboSimDevice/src/config.h`](lib/RoboSimDevice/src/config.h), and a
board's env can change them with `-D` flags:

```ini
[env:arduino_mega2560]
build_flags =
    ${env.build_flags}
    -D ROBOSIM_RX_QUEUE_DEPTH=4
    -D ROBOSIM_MAX_CHANNELS=2
```

| Setting | What it is | Default | Arduino Mega | Costs |
|---|---|---|---|---|
| `ROBOSIM_RX_QUEUE_DEPTH` | Messages waiting between two `poll()` calls (STOP never waits) | 64 | 4 | about 520 B each (470 B on AVR) |
| `ROBOSIM_MAX_CHANNELS` | Channels the device can hold (at most 7: `STATUS` must fit one line) | 7 | 2 | about 100 B each |
| `ROBOSIM_MAX_TELEMETRY_FIELDS` | `SET_TELEMETRY` fields kept; sets the telemetry buffer (channels × fields values) | 16 | 16 | 8 B per value (4 B on AVR) |
| `ROBOSIM_TEXTS_IN_FLASH` | Keep the `NACK` and `FAULT` texts in flash instead of RAM | off | on (AVR only) | saves about 1 KB of RAM |
| `ROBOSIM_DUAL_ENCODER` | Phase 7: a joint encoder per channel (`encoder2`, `pid_source`, `pos2`, `dual_encoder`) | 1 | 0 | a few hundred bytes of RAM |
| `ROBOSIM_TEST_MOVE` | Phase 7: `TEST_MOVE` and `TEST_MOVE_DONE`, `test_move_max` | 1 | 0 | about 60 B per channel |
| `ROBOSIM_GET_GAINS` | Phase 7: `GET_GAINS` → `GAINS` | 1 | 0 | code and texts |

A device built without one of the Phase 7 parts answers its message with
`NACK UNKNOWN_TYPE`, as any device whose `features` don't list it. With the
parts in, the device still answers `GET_GAINS` and `TEST_MOVE` only when the
sketch's `setFeatures()` lists `get_gains` / `test_move`.

Each one is checked when you compile (`static_assert`): a value out of range
stops the build with a message that says why. With the defaults the device
object is about 38 KB (most of it the 64-message queue); with the Mega's
settings, about 4.2 KB.

**On AVR, `double` is a 32-bit float.** The library keeps the values from the
host (limits, targets) in `double`, and checks a target against the limits
*before* rounding it to `float`, so it refuses exactly what FakeDevice
refuses. On AVR that check is a float check, because the chip has nothing
wider; and numbers the device sends carry 7 significant digits (`3.141593`)
instead of Python's shortest form. Both are fine for a motor, and the wire
format doesn't change.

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
| `cobs.h` | COBS encode and decode, for `bin1` frames |
| `bin1.h` | `bin1` type ids, fast layouts and byte helpers; the `ROBOSIM_BIN1` switch. The decoder and encoder above speak `bin1` after `setEncoding(Encoding::Bin1)` |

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
- **Pure C++17.** No Arduino headers and no C++ standard library, so the
  protocol code builds and is tested on a PC, and builds for AVR.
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

## 📦 Binary protocol v1 (`bin1`)

v0's JSON lines are easy to read but long: 500 Hz × 2 channels × `pos`,
`vel`, `err` needs 73 % of a 921,600 baud link. `bin1` sends the same
messages in short binary frames (COBS, the same CRC-16) and needs 22 %
([DEVICE_PROTOCOL.md §8](../docs/DEVICE_PROTOCOL.md#8-binary-protocol-v1-bin1-and-the-bandwidth)).

- **Every session starts in v0.** With `bin1` compiled in, `HELLO_ACK`
  lists `"encodings":["json0","bin1"]`. The app sends `SET_ENCODING bin1`;
  the device answers `ACK` in v0, then both sides switch.
- **Back to v0** on reset, on a new TCP client, and when the watchdog fires
  (`FAULT WATCHDOG` in `bin1`, then a lone newline).
- **No new buffers.** A frame is decoded into the line framer's buffer and
  encoded in place in the encoder's, so the Mega still fits its 75 % RAM
  budget (6140 of 6144 bytes: 4 bytes to spare).
- **`ROBOSIM_BIN1`** (1 in `platformio.ini`'s `[env]`, for every env)
  compiles it in. To build an env without it, give that env
  `build_flags = -std=gnu++17 -D ROBOSIM_BIN1=0 …` instead of
  `${env.build_flags}`: its `HELLO_ACK` then lists only `json0`, and
  `SET_ENCODING bin1` gets `NACK CONFIG`.
- **Tests:** `test_protocol_bin1` checks the codec against
  `vectors/protocol_vectors_bin1.h` (generated by the same Python tool as
  the v0 vectors). The conformance suite runs in both encodings on
  `native_device` (`backend/tests/test_firmware_native.py`), and
  `test_firmware_bin1.py` covers the switch, the watchdog, TCP reconnects
  and the bandwidth. Run just the `bin1` unit tests with
  `pio test -e native -d firmware -f test_protocol_bin1`.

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
