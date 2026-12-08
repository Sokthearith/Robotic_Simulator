# 🌐 Phase 4: Universal hardware support, the detailed plan

> **Status:** 🟡 done in simulation; bench tests HT-1…HT-9 on the new boards pending
> ([HARDWARE_TESTS.md](HARDWARE_TESTS.md)).

> **Why this phase exists:** Phase 3 built the firmware library and ran it on
> the PC and (built, not yet flashed) on an ESP32. Phase 4 makes the same
> library run on **other boards** (STM32, RP2040, an 8-bit Arduino), adds a
> **Wi-Fi / TCP link** next to USB serial, makes the app **follow what a
> device says it can do** (its `CAPABILITIES`), and turns the device test
> suite into a **conformance tool** anyone can run against their own board.
> It also clears two Phase 3 follow-ups.
>
> **Done when:**
> 1. The firmware library builds with **0 library warnings** for the
>    ESP32, an STM32 Nucleo-F446RE, a Raspberry Pi Pico (RP2040) and an
>    Arduino Mega 2560, in CI. Each port has an example wiring page.
> 2. A device works over **TCP exactly as over serial**: the conformance
>    suite passes against FakeDevice and the `native_device` firmware build,
>    over a pseudo-terminal **and** over TCP.
> 3. `robotic-simulator conformance` runs the device checks against any
>    device (serial, TCP, a spawned program) and writes a report. By default
>    it never moves a motor.
> 4. In the browser, a user connects to a device **over the network**, and
>    the wizard and controls show only what that device supports (for
>    example no *Set zero here* if it doesn't list `set_zero`). Playwright
>    tests do exactly this against FakeDevice.
> 5. In hardware mode, a move whose **path** collides is refused, not only a
>    colliding target.
> 6. Bench tests for the new boards are written and wait for the owner, like
>    Phase 3's.

| Step | What | Status |
|---|---|---|
| 1 | Wi-Fi / TCP transport (backend, FakeDevice, firmware) | ✅ backend and `native_device`; 🟡 `esp32_placeholder_wifi` builds, HT-7 pending |
| 2 | Firmware ports: STM32, RP2040, Arduino Mega | 🟡 build in CI with 0 library warnings; not flashed, HT-1…HT-9 pending |
| 3 | The app follows the device's capabilities | ✅ backend (P4-T8) and UI (P4-T9) |
| 4 | The conformance tool | ✅ (P4-T10) |
| 5 | Phase 3 follow-up: path collision check | ✅ synchronized moves (P4-H1), checked along the predicted motion (P4-T3, P4-H3) |

Each task on the [task board](#task-board) is its own branch and pull request,
and each one leaves the app working.

**Decisions already made:** everything in Phase 3's list
([PLAN-phase-3.md](PLAN-phase-3.md)); protocol v0 is unchanged in this phase.
[ADR-0010](adr/0010-tcp-transport.md), accepted by the owner on 2026-12-07:
plain TCP, the device listens on port 5757, one client at a time, no
authentication in v0, for a network you trust.

**Board choices** (no ADR: each one only touches its own port folder):

| Family | Board | Framework (PlatformIO) | Why |
|---|---|---|---|
| STM32 | Nucleo-F446RE | Arduino (stm32duino), `ststm32` | Cheap, common, hardware encoder timers; the Arduino API keeps the port close to the ESP32 one |
| RP2040 | Raspberry Pi Pico | Arduino (arduino-pico), the `maxgerhardt/platform-raspberrypi` platform at a **pinned commit** | PIO for step pulses and encoders; dual core (control on core 1). The official platform only has the older mbed core |
| AVR | Arduino Mega 2560 | Arduino, `atmelavr` | 8 KB of RAM fits protocol v0 with a small receive queue. **An Uno (2 KB) can't hold a 512-byte line plus the decoder:** it waits for the binary protocol v1 (Phase 5) |

These are **reference boards with example wiring**, not the owner's PCB: pins
come from each board's datasheet and are marked `EXAMPLE WIRING`, not
`PLACEHOLDER (NEEDS_HUMAN)`. Nothing is flashed and no motor is moved by an
agent ([SAFETY.md](SAFETY.md)).

```mermaid
flowchart LR
    subgraph Backend [Python backend]
        DC["DeviceClient"] --> TR{"transport"}
        TR --> SER["serial / pty"]
        TR --> TCP["tcp.py<br/>(new)"]
        CT["conformance tool<br/>(new)"] --> DC
    end
    subgraph FW [firmware/lib/RoboSimDevice]
        DEV["RoboSimDevice"] --> PORTS["boards/<br/>esp32 · stm32 · rp2040 · arduino"]
        DEV --> TT["TcpServerTransport<br/>(new)"]
    end
    SER <-->|"protocol v0"| DEV
    TCP <-->|"protocol v0 over Wi-Fi"| TT
```

**Layout** (new):

```
backend/src/robotic_simulator/
  hardware/transports/tcp.py       asyncio TCP client transport
  conformance/                     the device checks, levels, report (moved from tests/)
  collision/path.py                swept check along a joint-space move
firmware/
  lib/RoboSimDevice/src/config.h   compile-time sizes (queue depth, channels, telemetry buffer)
  lib/RoboSimDevice/src/transport/ TcpServerTransport (Arduino WiFiServer), PosixTcpTransport (PC)
  lib/RoboSimDevice/src/boards/stm32/    Stm32Board, StepDirMotor, TimerEncoder
  lib/RoboSimDevice/src/boards/rp2040/   Rp2040Board, PioStepMotor, PioQuadratureEncoder
  lib/RoboSimDevice/src/boards/arduino/  ArduinoBoard, PwmHBridgeMotor, InterruptQuadratureEncoder
  src/stm32_nucleo_f446re/  src/rp2040_pico/  src/arduino_mega2560/  (main.cpp + board_config.h)
docs/boards/                        one example-wiring page per board
docs/CONFORMANCE.md                 how to run the conformance tool on your board
```

---

## Step 1: Wi-Fi / TCP transport

### Tasks
- [x] **P4-T1** (#54) Backend: `hardware/transports/tcp.py` (asyncio `open_connection`, connect timeout 2 s, `TCP_NODELAY`, the same `Transport` interface as serial). `hw.connect {transport: "tcp", host, port}` works (default port 5757; `host` is a hostname, IPv4 or IPv6). A device that answers `# busy` and closes gives `HW_BUSY` with "another computer is connected to this device". FakeDevice gets `--tcp [HOST:]PORT` (binds `127.0.0.1` by default, one client at a time, `# busy` to a second one, the same stdin test hooks as `--pty`), and an in-process TCP server for tests. The conformance suite also runs against FakeDevice over TCP. Docs: WEBSOCKET_API §5/§6 (`tcp` no longer `NOT_AVAILABLE`), DEVICE_PROTOCOL §1 (transports: TCP, port, one client, `# busy`), SAFETY.md (the network rules of ADR-0010).
- [x] **P4-T4** (#61) Firmware: `lib/RoboSimDevice/src/transport/`: `TcpServerTransport` (any Arduino `WiFiServer`/`WiFiClient`, one client, `# busy` and close for a second one, a dropped client closed and the next accepted) and `PosixTcpTransport` for the PC. `native_device --tcp PORT`. A new env `esp32_placeholder_wifi`: the ESP32 placeholder app with Wi-Fi, credentials from a git-ignored `wifi_secrets.h` (a `wifi_secrets.example.h` is committed). Native tests for the transport's client handling with a fake server.

### Acceptance
- The conformance suite passes over TCP against FakeDevice and against `native_device --tcp` (the run against `native_device` is P4-T10's).
- Loopback ACK round trip over TCP: p95 < 5 ms over 1,000 `HEARTBEAT`s.
- Connecting to a closed port fails within 2.5 s with a plain reason; to a busy device with `HW_BUSY`.
- The client socket closes while a channel is enabled → FakeDevice and `native_device` stop it and latch `WATCHDOG` within `watchdog_ms` + 10 %, then accept a new client. The backend reports the device disconnected within 1 s.
- `esp32_placeholder_wifi` builds with 0 library warnings; `git grep` finds no SSID or password in the repository.

### Module notes
**Owner:** `hardware.transports`, `firmware.transport`. **Inputs / outputs:**
bytes ⇄ bytes over a socket. **Depends on:** ADR-0010; asyncio; Arduino
`WiFiServer`. **Tests:** pytest with an in-process TCP FakeDevice; native
Unity tests; conformance over TCP. **Protocol / HAL impact:** **no protocol
change** (same lines over TCP). Adds the `# busy` debug line convention and the
TCP rules to DEVICE_PROTOCOL §1. The WebSocket API's `tcp` transport becomes
available.

---

## Step 2: Firmware ports

### Tasks
- [x] **P4-T2** (#57) Portability first: `src/config.h` with the compile-time sizes (`ROBOSIM_RX_QUEUE_DEPTH`, `ROBOSIM_MAX_CHANNELS`, the telemetry buffer), every one checked with `static_assert`. The library builds on **AVR** (no libstdc++: C headers and a small `compat.h` instead of `<cmath>`/`<cstdint>`/`std::`; 16-bit `int`; `double` is 32-bit there, so the double limit compare is a float compare on AVR, which is documented). `platformio.ini` declares **every** Phase 4 env up front (`esp32_placeholder_wifi`, `stm32_nucleo_f446re`, `rp2040_pico`, `arduino_mega2560`) and a compile-only `avr_check` env (the library + sim channels, to prove it builds before the Arduino port lands). `.github/workflows/firmware-ports.yml` builds each env whose `src/<env>/` exists, caches `~/.platformio`, prints RAM and flash, and fails on any warning in `lib/RoboSimDevice`. HARDWARE_ABSTRACTION §6: memory settings and the board table.
- [x] **P4-T5** (#60) STM32 reference port (Nucleo-F446RE): `boards/stm32/`: `Stm32Board` (96-bit unique id, E-stop input, a 1 kHz `HardwareTimer` interrupt for `controlTick`; `lock()` masks that interrupt), `StepDirMotor` (a timer output-compare channel for step pulses, enable pin), `TimerEncoder` (a timer in encoder mode, 16-bit overflow extended in software). `src/stm32_nucleo_f446re/` with example wiring for a common step/dir driver. `docs/boards/stm32-nucleo-f446re.md` (wiring table, how to build and flash, the bench tests that apply).
- [x] **P4-T6** (#63) RP2040 port (Raspberry Pi Pico): `boards/rp2040/`: `Rp2040Board` (flash unique id, E-stop input, `controlTick` at 1 kHz on **core 1**, a pico-sdk mutex for `lock()`), `PioStepMotor` (step pulses from a PIO state machine), `PioQuadratureEncoder` (PIO). `src/rp2040_pico/`, `docs/boards/rp2040-pico.md`. The platform is pinned to a commit in `platformio.ini` (P4-T2 adds the env; this task fills in the commit).
- [x] **P4-T7** (#64) Arduino example (Mega 2560): `boards/arduino/`: plain Arduino API only, so it also works on other Arduino-compatible boards. `ArduinoBoard` (`micros()` extended to 64 bits, E-stop pin, `controlTick` paced from `loop()` or Timer1; `lock()` = interrupts off around channel access), `PwmHBridgeMotor` (a DC motor: PWM + direction pins), `InterruptQuadratureEncoder` (pin-change interrupts). `src/arduino_mega2560/` with **reduced settings**: receive queue depth 4, 2 channels, telemetry ≤ 100 Hz. RAM use ≤ 75 % of 8 KB. `docs/boards/arduino-mega2560.md` says plainly why an Uno can't run protocol v0.

### Acceptance
- `pio run` for `esp32_placeholder`, `esp32_placeholder_wifi`, `stm32_nucleo_f446re`, `rp2040_pico` and `arduino_mega2560` succeeds in CI with **0 warnings** in `lib/RoboSimDevice`, and each prints RAM and flash.
- `pio test -e native` still passes (≥ 82 tests) and `native_device` still passes the conformance suite: the portability changes don't change behaviour.
- `arduino_mega2560` RAM ≤ 75 %. `grep -c "EXAMPLE WIRING"` lists every pin of each new port; each wiring page names the driver and encoder it assumes.
- Each port answers `HELLO` from the end of `setup()` (no long start-up work after the transport is up), as in HARDWARE_ABSTRACTION §3.

### Module notes
**Owner:** `firmware.config`, `firmware.boards.*`. **Inputs / outputs:** board
pins and timers ⇄ `IMotor`, `IEncoder`, `IBoard`. **Depends on:** P4-T2 for
every port. **Tests:** compile in CI per env; the native tests and the
conformance suite for behaviour. **Protocol / HAL impact:** none on the
protocol. HARDWARE_ABSTRACTION §6 gains the memory settings and three board
rows. No board type reaches the backend or the frontend.

---

## Step 3: The app follows the device's capabilities

### Tasks
- [x] **P4-T8** (#59) Backend: a request a device can't do is refused before anything is sent, with a new WebSocket error code **`NOT_SUPPORTED`** and a plain reason: `hw.set_zero` without `set_zero` in `features`; a telemetry rate above `max_telemetry_hz`; `hw.map` of a joint to a channel whose `control` has no `position`. A hardware profile whose `motor` or `encoder` type isn't in that channel's `CAPABILITIES` lists is refused at `hw.map` with the channel and the types it does support. FakeDevice gets options to describe a smaller device (`features`, and per channel `motor`, `encoder`, `control`, `telemetry`), on the command line and in-process. Docs: WEBSOCKET_API §5/§6, the contract examples, `messages.ts`.
- [x] **P4-T9** (#71) Frontend: the connect wizard's step ① gets **"Network (Wi-Fi)"** next to the USB ports: host and port fields, the recent addresses, and the ADR-0010 notice before the first network connect. Each device card shows its channels in plain words (motor, encoder, control modes, telemetry, max rate). Controls the device doesn't support are hidden or disabled with the reason (*Set zero here*, `vbus` in the status bar…); `NOT_SUPPORTED` refusals read in plain words. Playwright `network-connect.spec.ts` (FakeDevice `--tcp`: connect by address, map, enable, move, STOP) and `capabilities.spec.ts` (a FakeDevice without `set_zero`: no *Set zero here*); axe 0 violations. UI_DESIGN.md and GETTING_STARTED.md ("Connect over Wi-Fi").

### Acceptance
- `hw.set_zero` on a device without `set_zero` → `NOT_SUPPORTED`, and FakeDevice receives nothing. Mapping a channel to an encoder type it doesn't list → refused, naming the supported types.
- Contract test: `NOT_SUPPORTED` and the TCP `hw.connect` round-trip through pydantic and the TS types.
- Both Playwright specs pass, and the Phase 2–3 specs still pass. The UI code still names no board type (CLAUDE.md).

### Module notes
**Owner:** `session`, `api`, `frontend.ui`. **Inputs / outputs:**
`CAPABILITIES` → what is allowed and shown. **Depends on:** P4-T1 (TCP, and
FakeDevice), P4-T8 for P4-T9. **Tests:** pytest WebSocket tests with reduced
FakeDevices; Vitest; Playwright. **Protocol / HAL impact:** no device protocol
change. The WebSocket API gains `NOT_SUPPORTED`.

---

## Step 4: The conformance tool

### Tasks
- [x] **P4-T10** (#69) Move the shared device checks from `backend/tests/device_conformance.py` into `robotic_simulator/conformance/`: each check has an id, a level and a plain-words description. **Levels:** `protocol` (the default: handshake, capabilities, heartbeat, watchdog with every channel disabled, CRC errors, every NACK code that needs no motion) and `motion` (enable, move, STOP first, faults, limits). `motion` runs only with `--allow-motion`, and prints the SAFETY.md §3 bench checklist first. CLI: `robotic-simulator conformance (--serial PORT | --tcp HOST[:PORT] | --spawn CMD | --fake) [--level protocol|motion] [--allow-motion] [--json REPORT]`, exit code 0 only if every check passes. The pytest wrappers run every check, at both levels, against FakeDevice (pty and TCP) and `native_device` (pty and TCP). `hardware.spec.ts`, `hardware-motion.spec.ts` and `wizard-jog.spec.ts` can run against `native_device` (`ROBOSIM_DEVICE_CMD`), and a CI job does so. `docs/CONFORMANCE.md`: how to test your own board, step by step.

### Acceptance
- `robotic-simulator conformance --fake` and `--spawn <native_device>` pass at both levels, over pty and TCP.
- At level `protocol`, a recording transport shows that **no** `ENABLE`, `SET_POSITION`, `SET_VELOCITY`, `SET_ZERO` or `CONFIGURE_JOINT` is sent. `--level motion` without `--allow-motion` exits with an error before connecting.
- The JSON report validates against `docs/schema/conformance-report-0.1.json`: device info, every check with its result and timing.
- The three Playwright specs pass against `native_device` in CI.

### Module notes
**Owner:** `conformance` (new), `cli`. **Inputs / outputs:** a device
connection → a report. **Depends on:** P4-T1 (TCP), P4-T4 (`native_device
--tcp`), P4-T8 (capability checks it reports). **Tests:** pytest against
FakeDevice and `native_device`; Playwright against `native_device`.
**Protocol / HAL impact:** none. It is the test that a new board passes the
protocol (HARDWARE_ABSTRACTION §7, "Adding new hardware").

---

## Step 5: Phase 3 follow-up, path collision check

### Tasks
- [x] **P4-T3** (#55) `collision/path.py`: check the straight joint-space move from the current command to the target at steps of at most 2° (or 2 mm) per joint. In hardware mode `joints.command` and `ik.solve {apply}` refuse a move whose path collides, with `COLLISION` and `details: {pairs, at}` (`at` is the fraction of the move, 0–1). Simulation mode is unchanged.

### Acceptance
- On the articulated arm, a pair of collision-free poses whose straight path passes through a collision (from the v4 interference sweep) is refused, with `at` within one step of the first colliding sample; FakeDevice receives nothing.
- A 90° move of the 6-joint arm is checked in < 20 ms (median).
- Every Phase 3 motion test still passes.

### Module notes
**Owner:** `collision`, `session`. **Inputs / outputs:** two joint vectors →
the first colliding sample, or none. **Depends on:** `collision`, `fk`.
**Tests:** pytest with v4 sweep poses. **Protocol / HAL impact:** none. The
WebSocket `COLLISION` error gains `details.at` (WEBSOCKET_API §6, applied by
the coordinator at close, since P4-T1 owns that file in wave 1).

---

## Helpers

Small tasks added while the phase ran (each its own PR, same rules):

- [x] **P4-H1** (#58) Hardware moves are synchronized: every joint gets the
  `vel_max` that makes it arrive with the slowest one, so the arm follows the
  straight joint-space line the path check samples.
- [x] **P4-H2** (#56) The wizard-jog e2e flake: step ④'s live numbers update
  in place instead of rebuilding the dialog, and the e2e axe helpers bring the
  page back to the front (axe finishes in a blank page of the same context).
- [x] **P4-H3** (#70) Check the predicted synchronized motion, not only the
  straight line; `COLLISION` details as `{pairs, at}`.
- [x] **P4-H4** (#62) The conformance check waits for the position instead of
  a fixed 0.2 s sleep (a CI flake).
- [x] **P4-H5** (#68) CI path filters also run the tests that read `docs/`
  and `backend/tests/{contract,golden}/`. Also: CI speed-up (#65), path
  filters, caches, one Playwright retry in CI.

## Results

Measured by the task PRs (on a developer machine unless it says CI):

| What | Result | Target |
|---|---|---|
| TCP: connect to a closed port | refused in 0.5 ms, plain reason | < 2.5 s |
| TCP: round trip, 1,000 requests ×3 (FakeDevice, loopback) | median 0.35 ms, p95 0.38–0.40 ms | p95 < 5 ms |
| TCP: client gone with a channel enabled → `WATCHDOG` | ≈ 251 ms (FakeDevice), 250.3 ms (`native_device --tcp`) | 250–275 ms |
| TCP: device gone → backend reports `disconnected` | 1.7 ms | < 1 s |
| Native firmware tests (`pio test -e native`) | 94/94 (82 before Phase 4, +12 transport tests) | ≥ 82 |
| Conformance tool: `--fake` and `--spawn native_device` | 32/32 checks at level `motion`, over pty and TCP | all pass |
| `esp32_placeholder` / `esp32_placeholder_wifi` | RAM 20.0 % / 22.8 %, flash 26.4 % / 35.6 % | builds, 0 warnings |
| `stm32_nucleo_f446re` | RAM 36.5 % (47,884 B), flash 12.7 % | builds, 0 warnings |
| `rp2040_pico` | RAM 17.7 % (46,356 B), flash 3.8 % | builds, 0 warnings |
| `arduino_mega2560` | RAM 74.8 % (6,128 of 8,192 B), flash 19.8 % | RAM ≤ 75 % |
| Path check of a 90° move of the 6-joint arm (`first_collision`) | median 10.0 ms | < 20 ms |
| Synchronized moves: bend off the checked line at the 25 % first-motion cap | ≤ 0.38° (two-link), ≤ 1.51° (articulated) | < 2° step |
| Browser specs against `native_device` (CI job) | `hardware`, `hardware-motion`, `wizard-jog`: 3/3 | pass |
| Path check along the predicted motion (P4-H3): a move clear on the straight line, into the floor at full speed | refused at full speed, clear at 25 %; prediction matches FakeDevice's motion; median < 20 ms | < 20 ms |
| Wizard network connect and capabilities (P4-T9) | unit 186 passed; `network-connect` and `capabilities` e2e pass, axe 0 violations | pass |

## Hardware tests (owner only)

Agents never flash a board or move a real motor. Each port's page in
`docs/boards/` lists the bench tests that apply to it, from
[HARDWARE_TESTS.md](HARDWARE_TESTS.md) (HT-1…HT-6), plus:

| ID | Test | Needs |
|---|---|---|
| HT-7 | Over Wi-Fi: connect by address, jog ±5°, then switch the router off: motion stops within `watchdog_ms`, `WATCHDOG` latched | an ESP32 with `esp32_placeholder_wifi` and HT-1 |
| HT-8 | `robotic-simulator conformance --serial PORT` at level `protocol` passes on each new board | that board flashed |
| HT-9 | The same at level `motion`, motor off the mechanism, E-stop in reach | HT-8 |

The owner records each result in the status board as `HW_OK HT-n <board>` or
`HW_FAIL HT-n <board> <notes>`.

## Follow-ups (not in Phase 4)

- mDNS discovery of network devices; an optional pairing code (ADR-0010 option 2).
- An Uno-class (2 KB) board: needs the binary protocol v1 (Phase 5).
- CAN and RS-485 transports.
- After STOP and re-enable, the joints go limp for a moment before holding (Phase 3 follow-up): look at it with the first real board, where it can be measured.
- CAN is now in Phase 5 for the owner's bench (ESP32 → MKS ODrive Mini, [ADR-0014](adr/0014-odrive-can-channel.md)); RS-485 stays a follow-up.
- From the task PRs (not done in Phase 4):
  - `ClosedLoopStepperSettings` is copied in `boards/esp32`, `boards/stm32` and `boards/rp2040`; the STM32 port includes `StreamTransport` from `boards/esp32/`. A small library helper task could move both into a shared `boards/common/` (#60, #63).
  - An example hardware profile per new board (e.g. `profiles/nucleo_f446re.yaml`, ST-LINK `0483:374B`); the board pages say to copy `placeholder_esp32.yaml` meanwhile (#60).
  - Boards that reset when the serial port opens (Mega, many ESP32s) can miss the first `HELLO`: a per-transport `open_delay_ms` in the profile (#64). The Mega page gives a hardware workaround.
  - A new command during a move is checked and synchronized from `q_cmd`, not from where the device is (slider drags in hardware mode) (#58).
  - Above the 25 % first-motion cap, the real path can bend off the checked straight line by more than the 2° step (up to ~16° at full speed on the articulated arm) (#58). ✅ Fixed: P4-H3 (#70) checks the predicted motion instead.
  - `ROBOSIM_DEVICE_CMD` is split on spaces in the e2e specs, so a path with a space doesn't work (#69 review).

## Risks

| Risk | Mitigation |
|---|---|
| A board's PlatformIO platform download is slow or flaky in CI | One cached workflow for the ports; the RP2040 platform pinned to a commit |
| The library doesn't fit or doesn't compile on AVR | P4-T2 proves it first with the compile-only `avr_check` env, before P4-T7 starts |
| A port's ISR or second core races the protocol code | The one-lock rule of HARDWARE_ABSTRACTION §6; `lock()` masks the control interrupt on single-core boards; reviewed against that rule |
| A network device is driven by a stranger | ADR-0010: only for a trusted network, said in the UI and SAFETY.md; the E-stop is the last layer |
| Timing tests flake over TCP on CI | The same tolerances as the pty runs; loopback only |
| A motion bug moves a real motor unexpectedly | Agents never touch real hardware. The conformance tool's default level sends no motion at all |

---

## Task board

Claim a task with `mkdir /home/den/Documents/RS-status/claims/<ID>` once
every task it depends on is MERGED. Edit only the files your task owns, plus
its tests. Docs listed with a task belong to that task. Any other doc change
goes under "Requests" in the PR, and the coordinator applies it when the phase
closes. A file can move to a later task once the earlier owner's PR is merged
(written "after T1").

**Firmware sharing rules (wave 2):** after T2 is merged, each of T4–T7 may
edit **only its own env section** of `firmware/platformio.ini` (T4:
`native_device`, `esp32_placeholder_wifi`; T5, T6, T7: their board's env).
None of them changes `protocol/`, `channel/`, `device/` or `sim/`: if a port
needs a library change, it asks the coordinator, who runs it as a helper task.

| ID | Task | Files it owns | Depends on | Branch |
|---|---|---|---|---|
| P4-T1 | Backend TCP transport + FakeDevice `--tcp` | `hardware/transports/tcp.py`, `hardware/transports/__init__.py`, `hardware/manager.py`, `hardware/devices/fake.py`, `api/schemas.py`, `frontend/src/api/messages.ts`, `backend/tests/contract/ws_examples.json`, `backend/tests/test_transport_tcp.py`, `backend/tests/test_fake_device_conformance.py`, `docs/WEBSOCKET_API.md`, `docs/DEVICE_PROTOCOL.md`, `docs/SAFETY.md` | ADR-0010 | feat/p4-t1-tcp |
| P4-T2 | Firmware portability + all envs + ports CI | `firmware/lib/RoboSimDevice/src/{config.h,compat.h}`, `firmware/lib/RoboSimDevice/src/{protocol,channel,device,sim}/*`, `firmware/lib/RoboSimDevice/library.json`, `firmware/platformio.ini`, `firmware/src/avr_check/*`, `.github/workflows/firmware-ports.yml`, `firmware/README.md`, `docs/DEVELOPMENT.md`, `docs/HARDWARE_ABSTRACTION.md` | — | feat/p4-t2-fw-portable |
| P4-T3 | Path collision check | `backend/src/robotic_simulator/collision/path.py`, `session/robot_session.py`, `backend/tests/test_path_collision.py` | — | feat/p4-t3-path-collision |
| P4-T4 | Firmware TCP transports | `firmware/lib/RoboSimDevice/src/transport/*`, `firmware/src/native_device/*`, `firmware/src/esp32_placeholder/*`, `firmware/.gitignore`, `firmware/test/test_transport/*` | T1, T2 | feat/p4-t4-fw-tcp |
| P4-T5 | STM32 Nucleo-F446RE port | `firmware/lib/RoboSimDevice/src/boards/stm32/*`, `firmware/src/stm32_nucleo_f446re/*`, `docs/boards/stm32-nucleo-f446re.md` | T2 | feat/p4-t5-fw-stm32 |
| P4-T6 | RP2040 Pico port | `firmware/lib/RoboSimDevice/src/boards/rp2040/*`, `firmware/src/rp2040_pico/*`, `docs/boards/rp2040-pico.md` | T2 | feat/p4-t6-fw-rp2040 |
| P4-T7 | Arduino Mega 2560 example | `firmware/lib/RoboSimDevice/src/boards/arduino/*`, `firmware/src/arduino_mega2560/*`, `docs/boards/arduino-mega2560.md` | T2 | feat/p4-t7-fw-arduino |
| P4-T8 | Backend capability checks + reduced FakeDevice | `session/hardware.py`, `hardware/devices/fake.py` (after T1), `api/schemas.py` (after T1), `frontend/src/api/messages.ts` (after T1), `backend/tests/contract/ws_examples.json` (after T1), `backend/tests/test_ws_capabilities.py`, `docs/WEBSOCKET_API.md` (after T1) | T1 | feat/p4-t8-capabilities |
| P4-T9 | Wizard: network connect + capability-driven controls | `frontend/src/ui/*`, `frontend/src/app/*`, `frontend/src/styles.css`, `frontend/tests/unit/*`, `frontend/tests/e2e/network-connect.spec.ts`, `frontend/tests/e2e/capabilities.spec.ts`, `docs/UI_DESIGN.md`, `docs/GETTING_STARTED.md` | T8 | feat/p4-t9-ui-caps |
| P4-T10 | Conformance tool + e2e against the firmware | `backend/src/robotic_simulator/conformance/*`, `backend/src/robotic_simulator/cli.py`, `backend/tests/device_conformance.py`, `backend/tests/test_fake_device_conformance.py` (after T1), `backend/tests/test_firmware_native.py`, `backend/tests/test_conformance_tool.py`, `docs/schema/conformance-report-0.1.json`, `docs/CONFORMANCE.md`, `frontend/playwright.config.ts`, `frontend/tests/e2e/{hardware,hardware-motion,wizard-jog}.spec.ts`, `.github/workflows/firmware.yml` | T1, T4, T8 | feat/p4-t10-conformance |

Paths under `api/`, `session/` and `hardware/` are in
`backend/src/robotic_simulator/`. The coordinator owns this plan,
`docs/ROADMAP.md`, `docs/ARCHITECTURE.md`, `docs/README.md`, `README.md`,
`CLAUDE.md`, `docs/HARDWARE_TESTS.md` and the ADRs.

**Waves:** T1, T2 and T3 start at once → T4, T5, T6, T7 and T8 → T9 and T10.

**Merging:** the coordinator merges each PR once CI is green, it is reviewed
and its tests are run (the owner's instruction for Phase 4, 2026-12-07).
