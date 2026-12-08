# 🛠️ Development Guide

How to set up, build, test and contribute. For the *why*, see
[ARCHITECTURE.md](ARCHITECTURE.md).

> Status: ✅ live since Phase 1.5 Step 1. Firmware (PlatformIO): ✅ the native
> unit tests and the PC build (`native_device`, pty or TCP); 🟡 the board
> builds (ESP32, STM32, RP2040, Arduino Mega) compile in CI and aren't
> flashed. ✅ The device conformance tool (Phase 4).

## Prerequisites

| Tool | Version | Who needs it |
|---|---|---|
| Python | ≥ 3.11 | Everyone |
| Node.js + npm | ≥ 20 LTS | Frontend contributors, and anyone running from a git checkout (to build the UI once) |
| PlatformIO Core | ≥ 6.1 (`pip install platformio`) | Firmware contributors (Phase 3). The native tests also need `g++` or `clang++` |
| git | any recent | Everyone |

## Setup

```bash
python3 -m venv .venv && source .venv/bin/activate
```

```bash
pip install -e "backend[dev]"
```

```bash
npm --prefix frontend ci
```

## Run

**Development** (two terminals; the UI reloads instantly on save):

```bash
robotic-simulator --no-browser --reload
```

```bash
npm --prefix frontend run dev
```

Open http://localhost:5173. Vite forwards `/api` and `/ws` to the backend on
:8000. If :8000 is busy the backend picks the next free port and warns you;
the Vite proxy then can't reach it, so free :8000 or set `BACKEND_URL`.

**Several copies at once** (e.g. one per git worktree): give each its own
ports with `BACKEND_PORT` and `UI_PORT`. Vite and Playwright both read them:

```bash
export BACKEND_PORT=8002 UI_PORT=5175
```

```bash
robotic-simulator --no-browser --port $BACKEND_PORT
```

```bash
npm --prefix frontend run dev
```

Playwright reuses any server already listening on its ports, so two copies
sharing ports would test each other's code.

**Like an end user** (one process, no Node at run time):

```bash
npm --prefix frontend run build
```

```bash
robotic-simulator
```

The build is copied into `backend/src/robotic_simulator/web/` (git-ignored),
and the backend serves it at http://localhost:8000. Without a build, `/`
shows a page explaining these two options.

`robotic-simulator --help` lists the options: `--port`, `--host` (default
`127.0.0.1`), `--no-browser`, `--reload`, `--report FILE` to save the
browser self-test report, and `--robots-dir DIR` to load robot files from
another folder (default: `robots/` in the repository).

**A simulated device** (no hardware needed; Linux and macOS):

```bash
python -m robotic_simulator.hardware.devices.fake --pty
```

This runs a FakeDevice on a pseudo-terminal and prints its serial port path
as the first line. Options: `--channels` (default 2) and `--watchdog-ms`
(default 250).

While it runs, type test hooks on its stdin, one per line. Each gets one
reply line on stdout, `ok …` or `error: …`, so a script (or the Playwright
hardware test) can wait for it:

| Command | Does |
|---|---|
| `fault <CODE> [<ch>\|all]` | Raises a fault as the hardware would: `FOLLOWING_ERROR`, `ENCODER`, `LIMIT`, `OVERCURRENT`, `OVERTEMP` or `UNDERVOLTAGE`, on channel 0 by default |
| `estop on` / `estop off` | Presses or releases the E-stop input. After `off`, the fault stays latched until the app clears it |
| `stall <ch> [on\|off]` | Blocks a motor, so a following error builds up once it moves |
| `status` | Prints the E-stop state and each channel's state and fault |
| `help` | Lists the commands |

## Test

| What | Command |
|---|---|
| Python lint and format | `ruff check . && ruff format --check .` |
| Python tests (incl. v4 golden baselines) | `pytest backend` |
| TypeScript types | `npm --prefix frontend run typecheck` |
| Frontend lint | `npm --prefix frontend run lint` |
| Frontend unit tests | `npm --prefix frontend test` |
| Browser self-test (Playwright) | `npm --prefix frontend run test:e2e` |
| Firmware unit tests (on the PC) | `pio test -e native -d firmware` |
| Device conformance checks (FakeDevice) | `robotic-simulator conformance --fake --level motion --allow-motion` ([CONFORMANCE.md](CONFORMANCE.md)) |

The Playwright run starts the backend and Vite itself. The first time,
install its browser: `cd frontend && npx playwright install chromium`.
If `robotic-simulator` isn't on your `PATH` (venv not activated), point to it:
`ROBOTIC_SIMULATOR_CMD=../.venv/bin/robotic-simulator`.

`tests/e2e/hardware.spec.ts` runs the Phase 2 "Done when" flow twice: with
the in-process FakeDevice, and with a FakeDevice on a pseudo-terminal that it
starts itself (`python -m robotic_simulator.hardware.devices.fake --pty`) and
injects a fault into through stdin. It uses the `python` next to
`ROBOTIC_SIMULATOR_CMD`, else `python3`; set `ROBOTIC_SIMULATOR_PYTHON` to
choose another. It also runs axe on the wizard, the fault banner and the
status bar.

### Regression baselines

- `backend/tests/golden/v4_fk_ik.json` is generated from the **frozen v4
  file** by `python tools/make_v4_baselines.py`. It holds 446 FK cases and
  1,390 IK steps (the three v4 paths plus random and out-of-reach targets).
  Re-running the script must give a byte-identical file.
  API results must match it exactly on every Python version. The unrounded
  joint vectors match exactly on Python 3.12+; on 3.11 they may differ by
  float noise (< 1e-12), because 3.12 changed how `sum()` adds floats.
- The browser self-test (`/?selftest=1`) is compared with
  `legacy/v4/robot_visualizer_4_selftest.json` by
  `frontend/tests/e2e/selftest.spec.ts`.
- `frontend/tests/unit/buildRobot.test.ts` checks the generic builder
  (`viewer/buildRobot.ts`) against the legacy rigs: every part's name,
  shape, material and world-space collision samples, and the drawn TCP
  against the golden FK. It builds robots from the served JSON in
  `frontend/tests/fixtures/robots/`, written by
  `.venv/bin/python tools/make_robot_fixtures.py`;
  `backend/tests/test_robot_fixtures.py` fails if a committed fixture is
  stale. Rerun the tool after changing a robot file or the loader.
- `backend/tests/golden/v4_parts.json` records every v4 part (shape,
  material, world pose at 4 joint poses), written from the v4 mesh builders
  in Phase 1.5 Step 2. **It is frozen:** the builders were deleted in the
  Phase 1.5 final integration, so it can't be regenerated (`legacy/v4/` has
  the original code). `backend/tests/test_robot_conversion.py` and
  `frontend/tests/unit/buildRobot.test.ts` check `robots/articulated.yaml`,
  `robots/scara.yaml` and the generic builder against it.
- `backend/tests/golden/v4_interference.json` holds the browser's
  interference check on the generic rig: 500 seeded random poses per robot
  plus both sides of every contact onset. It is written by
  `frontend/tests/unit/v4Interference.test.ts`
  (`npm --prefix frontend test -- -u v4Interference`), and
  `backend/tests/test_collision.py` checks the backend collision module
  against it and against the v4 sweep counts in
  `legacy/v4/robot_visualizer_4_selftest.json`.

### Robot file schema

`docs/schema/robot-description-0.1.json` is generated from the pydantic
models in `backend/src/robotic_simulator/model/schema.py`. After changing
them, run `.venv/bin/python tools/make_robot_schema.py`; a test fails if
the committed file is stale.

### Kinematics speed

`.venv/bin/python tools/bench_kinematics.py` times FK, the Jacobian and IK
for every robot file and checks the 6-DOF IK goal (median < 5 ms).

### Firmware

The firmware is one PlatformIO project in `firmware/`
([firmware/README.md](../firmware/README.md) explains each folder). Install
PlatformIO with `pip install platformio`; no board is needed. Its
environments:

| Environment | Command | Status |
|---|---|---|
| `native`: Unity unit tests on the PC | `pio test -e native -d firmware` | ✅ |
| `native_device`: the device as a PC program on a pseudo-terminal | `pio run -e native_device -d firmware` | ✅ |
| `esp32_placeholder`: a generic ESP32 dev board, placeholder pins | `pio run -e esp32_placeholder -d firmware` | 🟡 compile only |
| `avr_check`: the library + two simulated channels on the Arduino Mega's settings | `pio run -e avr_check -d firmware` | ✅ compile only |
| `esp32_placeholder_wifi`: the ESP32 app over Wi-Fi (`src/esp32_placeholder/` with `ROBOSIM_WIFI=1`, TCP port 5757; credentials from a git-ignored `wifi_secrets.h`, copy `wifi_secrets.example.h`) | `pio run -e esp32_placeholder_wifi -d firmware` | 🟡 compile only |
| `stm32_nucleo_f446re`: STM32 Nucleo-F446RE, example wiring | `pio run -e stm32_nucleo_f446re -d firmware` | 🟡 compile only |
| `rp2040_pico`: Raspberry Pi Pico, example wiring | `pio run -e rp2040_pico -d firmware` | 🟡 compile only |
| `arduino_mega2560`: Arduino Mega 2560, example wiring, reduced settings | `pio run -e arduino_mega2560 -d firmware` | 🟡 compile only (RAM ≤ 75 %) |

Each board env builds only its own folder, `firmware/src/<env>/`
(`build_src_filter`); `pio test -e native` builds none of them. An env whose
folder doesn't exist yet has nothing to build and `pio run` fails for it. Every
platform is pinned in `platformio.ini` (`espressif32@9.0.0`, `ststm32@20.1.0`,
`atmelavr@5.3.0`, and the RP2040 platform at a git commit), so local builds
and CI's are the same. The first build of each downloads its toolchain.

> **🚫 Agents never flash a board.** No `pio run -t upload`, no
> `pio device monitor`, no real serial port: compile only, pseudo-terminals
> only ([SAFETY.md](SAFETY.md)). Flashing is the project owner's step, at the
> bench ([HARDWARE_TESTS.md](HARDWARE_TESTS.md)). That holds for every board
> env, `avr_check` included: it is never flashed by anyone.

**Run the firmware on your PC.** `native_device` is the real device code with
simulated motors. Build it and start it on a pseudo-terminal:

```bash
pio run -e native_device -d firmware
firmware/.pio/build/native_device/program --pty
```

The first line it prints is the port (e.g. `/dev/pts/7`); open it from the
app's *Connect* dialog as you would FakeDevice's. `--tcp [HOST:]PORT` instead
of `--pty` makes it listen on TCP like a Wi-Fi board (e.g. `--tcp 5757`). It takes FakeDevice's
options (`--channels N`, `--watchdog-ms MS`) and its stdin test hooks
(`fault ENCODER 1`, `estop on`, `stall 0`, `status`, `help`). Ctrl-C stops it.

**The device conformance checks** (`backend/src/robotic_simulator/conformance/`,
run with `robotic-simulator conformance`, [CONFORMANCE.md](CONFORMANCE.md))
are one set of scenarios run against both FakeDevice and `native_device`, over
a pseudo-terminal and TCP, so the two can't drift apart. The pytest wrappers
need the binary:

```bash
ROBOSIM_FIRMWARE_BIN=firmware/.pio/build/native_device/program .venv/bin/pytest backend -q -W error
```

Without the variable, the firmware tests are skipped if the binary isn't
built; with it, a missing binary fails the run (CI sets it,
`.github/workflows/firmware.yml`).

**Build for the ESP32** (compile only; the first run downloads the toolchain):

```bash
pio run -e esp32_placeholder -d firmware
```

The platform is pinned (`espressif32@9.0.0` in `platformio.ini`), so this
build, CI's (`.github/workflows/firmware-esp32.yml`) and the owner's flash are
the same. CI fails on any compiler warning in `lib/RoboSimDevice` or the
application.

**Build for the other boards** (compile only), the same way:

```bash
pio run -e avr_check -d firmware             # the library on AVR: must stay ≤ 75 % RAM
pio run -e esp32_placeholder_wifi -d firmware
pio run -e stm32_nucleo_f446re -d firmware
pio run -e rp2040_pico -d firmware
pio run -e arduino_mega2560 -d firmware      # must stay ≤ 75 % RAM
```

Each build ends with the RAM and flash it uses. CI
(`.github/workflows/firmware-ports.yml`) builds every one of these envs whose
folder exists, skips the others with a note, prints RAM and flash, fails on
any compiler warning in `lib/RoboSimDevice` or the env's `src/`, and fails
the Mega envs over 75 % RAM. To see the warnings CI sees, build with
`PLATFORMIO_BUILD_FLAGS="-Wall -Wextra"`.

The library's memory sizes (receive queue, channels, telemetry buffer) are
compile-time settings in `firmware/lib/RoboSimDevice/src/config.h`, set per
env with `-D` (the Mega's: `-D ROBOSIM_RX_QUEUE_DEPTH=4 -D ROBOSIM_MAX_CHANNELS=2`);
see [HARDWARE_ABSTRACTION.md §6](HARDWARE_ABSTRACTION.md#6-firmware-library--phase-3).
The library only includes C headers (`<math.h>`, `<stdint.h>`…) and calls
`robosim::isfinite`, `fabs`… from `compat.h`, never `std::`: avr-gcc has no
C++ standard library, and `avr_check` fails to build if one slips in.

**The Python codec is the reference for the firmware's protocol code.**
`firmware/test/vectors/protocol_vectors.h` is generated from it: about 2,500
lines with the Python decoder's decision for each (accepted with its fields,
or dropped with its reason), about 330 device messages with the exact bytes
Python writes, 5,000 doubles with their `repr()`, and CRCs. Regenerate it
after changing the codec or the example lines in DEVICE_PROTOCOL.md:

```bash
.venv/bin/python tools/make_protocol_vectors.py
```

`--check` fails if the committed file is stale (CI runs it). To check that
Python decodes every line the firmware encoder writes, unchanged (every suite
appends to the file, so start with an empty one):

```bash
rm -f /tmp/replies.txt
ROBOSIM_REPLIES_FILE=/tmp/replies.txt pio test -e native -d firmware
```

```bash
.venv/bin/python tools/make_protocol_vectors.py --verify /tmp/replies.txt
```

**Binary protocol v1 (`bin1`, Phase 6).** The same tool writes
`firmware/test/vectors/protocol_vectors_bin1.h`, and the firmware's
`test_protocol_bin1` suite checks the same bytes
([DEVICE_PROTOCOL.md §8](DEVICE_PROTOCOL.md#8-binary-protocol-v1-bin1-and-the-bandwidth)).
Two switches turn it off, one on each side:

- **Host:** `ROBOTIC_SIMULATOR_BIN1=0` (or `no`, `off`, `false`) before
  starting the backend keeps every device link in v0's JSON lines, so you can
  read it in a serial monitor. Without it, the backend switches to `bin1`
  whenever the device offers it. In code: `DeviceClient(..., bin1=False)`.
- **Firmware:** the `ROBOSIM_BIN1` build flag, set to 1 for every env in
  `firmware/platformio.ini`'s `[env]` section. To build an env without
  `bin1` (its `HELLO_ACK` then lists only `json0`), give it
  `build_flags = -std=gnu++17 -D ROBOSIM_BIN1=0 …` instead of
  `${env.build_flags}`. With `bin1` on, the Mega uses 6140 of its 6144-byte
  budget (75 % of 8 KB): 4 bytes to spare.

### Test layers

```mermaid
flowchart TB
    U["Unit tests<br/>math, unit parsing, codec, mapping"] --> G["Golden / regression<br/>FK and IK vs v4 baselines"]
    G --> C["Contract tests<br/>WebSocket messages: pydantic ↔ TypeScript"]
    C --> E["End-to-end<br/>Playwright self-test in a real browser"]
    E --> H["Hardware-in-the-loop<br/>FakeDevice first, then the real ESP32 (Phase 3)"]
```

- **The v4 baselines are sacred.** If a change alters a golden value,
  explain why in the pull request.
- **No hardware needed for CI:** `FakeDevice` implements the full device
  protocol in Python, the firmware's tests run on the PC, and the firmware's
  PC build passes the same conformance suite as FakeDevice.

## Build a release

```bash
npm --prefix frontend run build
```

```bash
python -m build backend
```

(`pip install build` first.) The frontend build is copied into `backend/src/robotic_simulator/web/` and
packed into the wheel, so users only need `pip install` and never Node.

## The v4 reference prototype

`legacy/v4/` is frozen: never edit it. It still runs on its own (it loads
Three.js from a CDN, so it needs internet):

```bash
python3 legacy/v4/robot_visualizer_4.py --no-browser --port 8000
```

Its self-test report (the regression baseline) came from:

```bash
python3 legacy/v4/robot_visualizer_4.py --report /tmp/v4_selftest.json
```

then opening `http://localhost:8000/?selftest=1`.

## Conventions

- **Units:** SI inside code and on every wire. Degrees and mm only in the UI
  and in robot files as `"90deg"` strings ([ADR-0002](adr/0002-frames-and-units.md)).
- **Frames:** Z-up. The viewer's root group is the only place that converts to Three.js Y-up.
- **Python:** type hints everywhere; kinematics functions are pure; dataclasses or pydantic models for data.
- **TypeScript:** `strict: true`; no `any` in `api/messages.ts`.
- **Naming:** joint (robot concept) vs channel (device concept); the mapping connects them.
- **Docs:** every interface change updates its doc in the same pull request. Big decisions get an [ADR](adr/0000-template.md).

## Git workflow

- `main` stays runnable. Work happens on branches: `feat/…`, `fix/…`, `docs/…`, `refactor/…`.
- One plan step per pull request. The PR description says which step, and how it was tested.
- Commit messages are imperative ("Add YAML robot loader"), with a body that explains *why*.
- CI must pass before merging.
