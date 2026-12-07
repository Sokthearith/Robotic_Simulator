# 🔩 Phase 3: Embedded integration, the detailed plan

> **Why this phase exists:** Phase 2 built the path from the browser to a
> device, and tested it against **FakeDevice**. Phase 3 builds the other end,
> the **firmware library** that runs on the microcontroller. It also makes the
> robot **move on hardware**: joint ↔ channel mapping, `HardwareJoints`,
> *Enable motors*, jog and the ghost robot. The first target is an ESP32 on
> the project owner's custom closed-loop stepper PCB.
>
> **Done when:**
> 1. The firmware library's native tests pass (`pio test -e native`), and it
>    builds for the ESP32 (`pio run -e esp32_placeholder`).
> 2. The firmware, built for the PC (`native_device`) and run on a
>    pseudo-terminal, passes the **same device tests as FakeDevice**:
>    handshake, heartbeat, watchdog, STOP first, telemetry rate, fault latch.
> 3. In the browser, against FakeDevice (in-process and on a pseudo-terminal),
>    a user maps joints, jogs a joint in wizard step ④, presses *Enable motors*
>    and moves the robot with IK and FK. The 3D view shows the **measured**
>    robot, with a **ghost** of the commanded one. Out-of-limit and colliding
>    targets are refused, and the first motion is capped at 25 % speed. A
>    Playwright test does exactly this.
> 4. The bench tests for a real board are written in
>    [HARDWARE_TESTS.md](HARDWARE_TESTS.md) and wait for the owner. Until they
>    pass, Phase 3 is 🟡 "done in simulation, hardware test pending".

> **Status: 🟡 done in simulation, hardware test pending** (closed 2026-12-07).
> Items 1–3 pass on `main`, and item 4 is written. The bench tests wait for
> the real PCB facts: the 27 `PLACEHOLDER (NEEDS_HUMAN)` values in
> `firmware/src/esp32_placeholder/board_config.h`. See
> [What was built](#what-was-built) for the numbers.

| Step | What | Status |
|---|---|---|
| 1 | Firmware: protocol v0 and the channel core | ✅ |
| 2 | Firmware: the device, a PC build, and the ESP32 port | ✅ PC build · 🟡 ESP32 built, bench tests pending |
| 3 | Backend: mapping, hardware profiles, `HardwareJoints` | ✅ |
| 4 | Backend: motion in hardware mode (enable, jog, limits, collision) | ✅ |
| 5 | UI: *Enable motors*, wizard step ④, ghost robot | ✅ |

Each task on the [task board](#task-board) is its own branch and pull request,
and each one leaves the app working.

**Decisions already made:** kinematics in Python, real-time control on the
microcontroller ([ADR-0001](adr/0001-kinematics-in-python-backend.md),
[ADR-0006](adr/0006-real-time-control-on-microcontroller.md)); protocol v0 is
JSON lines + CRC-16 ([ADR-0007](adr/0007-device-protocol-v0-framing.md)), and
`CAPABILITIES` may span lines ([ADR-0009](adr/0009-capabilities-across-lines.md));
`WATCHDOG` latches (DEVICE_PROTOCOL §5/§6); the firmware library's shape is
[HARDWARE_ABSTRACTION.md §6](HARDWARE_ABSTRACTION.md#6-firmware-library--phase-3);
the hardware profile format is [§5](HARDWARE_ABSTRACTION.md#5-hardware-profile-separate-from-the-robot-file).
**FakeDevice is the reference:** where the firmware and FakeDevice disagree,
DEVICE_PROTOCOL.md decides, and the other one is fixed.

> ⚠️ **The custom PCB is unknown** (pin map, stepper driver, encoder part and
> CPR, gear ratio: `NEEDS_HUMAN` since 2026-12-06). Phase 3 uses a
> **placeholder board config** for a generic ESP32 dev board. Every invented
> value is marked `PLACEHOLDER (NEEDS_HUMAN)` in the code. Nothing is
> flashed to a real board, and no real motor is moved by an agent
> ([SAFETY.md](SAFETY.md)).

```mermaid
flowchart LR
    subgraph Backend [Python backend]
        HJ["HardwareJoints<br/>(joints/hardware.py)"] --> MAP["mapping.py<br/>joint ⇄ actuator"]
        MAP --> DC["DeviceClient<br/>(Phase 2)"]
    end
    subgraph FW [firmware/ · C++ · PlatformIO]
        PR["protocol/<br/>CRC · framing · JSON"] --> DEV["RoboSimDevice<br/>watchdog · faults · telemetry"]
        DEV --> CH["Channel<br/>motor + encoder + PID + limits"]
    end
    DC <-->|"protocol v0"| PR
    CH --> E32["ESP32 port<br/>(placeholder pins)"]
    CH --> SIM["Sim motor + encoder<br/>(native_device on a pty)"]
```

**Layout** (new):

```
firmware/
  platformio.ini                 envs: native (tests), native_device (PC build), esp32_placeholder
  lib/RoboSimDevice/
    library.json
    src/RoboSimDevice.h          the one include for a board port
    src/protocol/                CRC-16, line framing, JSON v0 messages
    src/channel/                 IMotor, IEncoder, IController, PidController, Channel
    src/device/                  RoboSimDevice: dispatch, watchdog, faults, telemetry
    src/sim/                     SimMotor + SimEncoder (the FakeDevice plant, in C++)
    src/boards/esp32/            Esp32Board, StepDirMotor, QuadratureEncoder (PCNT)
  src/native_device/main.cpp     the library on a pseudo-terminal, for tests
  src/esp32_placeholder/         main.cpp + board_config.h (PLACEHOLDER pins)
  test/                          Unity tests per module
backend/src/robotic_simulator/
  hardware/mapping.py            joint ⇄ actuator conversion and limits
  hardware/profiles/             hardware profile loader (hardware-profile/0.1)
  joints/hardware.py             HardwareJoints
profiles/                        example hardware profiles
```

---

## Step 1: Firmware, protocol v0 and the channel core

### Tasks
- [x] **P3-T1** `firmware/` PlatformIO project and `lib/RoboSimDevice/src/protocol/`: CRC-16/CCITT-FALSE; a line framer fed one byte at a time (512-byte limit, `\r\n` accepted, `#` debug lines, drop counters by reason as in DEVICE_PROTOCOL §2); decode every host → device message into typed structs with the same receiving rules as the Python codec (unknown fields, duplicate keys, wrong JSON types, NaN are rejected); encode every device → host message. A strict JSON reader and writer of its own (no ArduinoJson: it can't reject duplicate keys and wrong types the way the protocol needs), no heap use after start-up. Test vectors exported from the Python codec by `tools/make_protocol_vectors.py`. All three environments are declared in `platformio.ini`, and CI gets a firmware job that runs `pio test -e native`.
- [x] **P3-T2** `lib/RoboSimDevice/src/channel/` and `src/sim/`: the interfaces from HARDWARE_ABSTRACTION §6 (`IMotor`, `IEncoder`, `IController`); `PidController` (anti-windup, derivative on measurement); a trapezoidal setpoint generator (velocity and acceleration limits); `Channel` = motor + encoder + controller + limits: position and velocity modes, stop modes `decel` / `hold` / `disable`, `LIMIT` and `FOLLOWING_ERROR` checks, a latched per-channel fault, `SET_ZERO`; `SimMotor` + `SimEncoder`, the same first-order-lag plant as FakeDevice. Pure C++, no Arduino headers, so it runs in `native`.

### Acceptance
- CRC of `123456789` is `0x29B1`. Every complete line in DEVICE_PROTOCOL.md decodes.
- On the exported vector set (≥ 1,000 lines, valid and invalid), the firmware's accept/reject decision and drop reason **equal the Python codec's** for every line. Every encoded reply decodes in Python unchanged.
- A 513-byte line is rejected; a line fed 1 byte at a time decodes the same as a whole one.
- `Channel` at 1 kHz with the sim plant: a 1 rad step settles within 2 % in the time the trapezoid predicts + 10 %; velocity never exceeds the limit by more than 1 %.
- A blocked sim motor raises `FOLLOWING_ERROR` once the error passes the threshold and disables; a target outside `[min, max]` is refused (`LIMIT`); `decel` stops within `v² / 2a` + 1 %.
- After a fault, motion is refused until `clear` and `enable`.

### Module notes
**Owner:** `firmware.protocol`, `firmware.channel`. **Inputs / outputs:**
bytes ⇄ typed messages; setpoints + encoder counts → motor output.
**Depends on:** nothing board-specific (the JSON reader is the library's own). **Tests:** Unity in
`pio test -e native`. **Protocol / HAL impact:** implements protocol v0 on
the device side, without changing it. Defines the firmware HAL interfaces as
documented in HARDWARE_ABSTRACTION §6.

---

## Step 2: Firmware, the device, a PC build, and the ESP32 port

### Tasks
- [x] **P3-T3** `lib/RoboSimDevice/src/device/` and `RoboSimDevice.h`: `RoboSimDevice(name, board, fw)`, `addChannel`, `begin(stream, baud)`, `poll()`. It handles every message in DEVICE_PROTOCOL §3 with the ACK/NACK codes of §6: `HELLO` (turns telemetry off), `CAPABILITIES` over several lines (ADR-0009), `STATUS`, `CONFIGURE_JOINT` (refused while enabled), the watchdog (armed by the first valid message, `stop_mode` on every enabled channel, `FAULT WATCHDOG` once, telemetry off, latched), **STOP processed before queued messages**, with queued motion answered `NACK STOPPED`, telemetry at the requested rate, `ESTOP` from a board input. Time and the stream are injected, so all of it is tested in `native`.
- [x] **P3-T4** `src/native_device/main.cpp`: the library with N sim channels on a pseudo-terminal. It prints the port path, like `fake --pty`, and takes the same stdin test hooks (`fault`, `estop`, `stall`, `status`). `backend/tests/device_conformance.py` holds the Phase 2 device scenarios as one shared suite. `test_fake_device_conformance.py` runs it against FakeDevice, and `test_firmware_native.py` against the `native_device` binary (skipped when it isn't built). A CI workflow builds the binary and runs it.
- [x] **P3-T5** `lib/RoboSimDevice/src/boards/esp32/` and `src/esp32_placeholder/`: `Esp32Board` (unique id, E-stop input, a 1 kHz control task on core 1), `StepDirMotor` (step pulses from a hardware timer or RMT, enable pin), `QuadratureEncoder` (PCNT, with overflow handling); `board_config.h` holds the **placeholder** pin map for a generic ESP32 dev board, every value marked `PLACEHOLDER (NEEDS_HUMAN)`. The `HELLO` is answered within 50 ms of the end of boot (HARDWARE_ABSTRACTION §3, DTR/RTS reset). A CI workflow runs `pio run -e esp32_placeholder` (cached toolchain). `docs/HARDWARE_TESTS.md` holds bench tests HT-1…HT-6 from SAFETY.md §3.

### Acceptance
- Native device tests: every row of DEVICE_PROTOCOL §5 and every NACK code of §6 has a test. STOP queued behind 50 messages is processed first. With an injected clock, the watchdog fires at `watchdog_ms` ± 1 ms and reports `FAULT WATCHDOG` once.
- **Conformance:** the shared suite passes against FakeDevice **and** against `native_device` on a pseudo-terminal: handshake < 50 ms; heartbeats keep the watchdog quiet; silence → `FAULT WATCHDOG` within `watchdog_ms` + 10 %; telemetry at 100 Hz for 2 s gives 200 ± 4 frames; STOP first; a fault latches until `CLEAR_FAULT` + `ENABLE`. 4 channels → multi-line `CAPABILITIES` collected by `DeviceClient`.
- The backend connects to `native_device` through the normal `hw.connect {transport: "serial", port}`. Nothing in the backend knows it is firmware rather than FakeDevice.
- `pio run -e esp32_placeholder` builds with no warnings in library code, and prints flash and RAM use. `grep -c "PLACEHOLDER (NEEDS_HUMAN)"` lists every invented pin and part.

### Module notes
**Owner:** `firmware.device`, `firmware.boards.esp32`, `tools`/tests for
conformance. **Inputs / outputs:** a byte stream ⇄ channels; board pins.
**Depends on:** T1, T2; ESP-IDF/Arduino-ESP32 through PlatformIO for the
board port. **Tests:** `native` Unity tests; pytest conformance against
the PC build; `esp32_placeholder` compile. **Protocol / HAL impact:** the
first device-side implementation of protocol v0. No protocol change. Any
disagreement with FakeDevice is fixed on the wrong side, with a test.

---

## Step 3: Backend, mapping, hardware profiles, `HardwareJoints`

### Tasks
- [x] **P3-T6** `hardware/mapping.py`: `JointMapping(gear_ratio, direction, zero_offset)` with `to_actuator` / `to_joint` for positions, velocities and limits (HARDWARE_ABSTRACTION §4; `direction: -1` swaps min and max). `hardware/profiles/`: the `hardware-profile/0.1` loader (YAML, units as strings like the robot loader, errors with file and line), a JSON Schema in `docs/schema/hardware-profile-0.1.json`, and examples in `profiles/`: `two_link_arm_fake.yaml` and `placeholder_esp32.yaml`. A profile overrides the robot file's `hardware:` defaults ([ROBOT_DESCRIPTION.md §7](ROBOT_DESCRIPTION.md)).
- [x] **P3-T7** `joints/hardware.py`: **`HardwareJoints(JointStateSource)`** over a `ManagedDevice` and the mapping. `configure()` sends `CONFIGURE_JOINT` for each mapped channel, with the joint limits converted to actuator limits. `command(q, qd_max)` **rejects** (doesn't clamp) out-of-limit vectors, sends `SET_POSITION` with `vel_max` from `qd_max`, and may be called from a worker thread (it hands over to the event loop). `read()` gives the latest telemetry mapped to joints, with `q_cmd` the last accepted command. `stop()` sends `STOP hold`. Telemetry older than 3 frames marks the state stale.

### Acceptance
- `to_joint(to_actuator(x)) == x` within 1e-12 over 10,000 random values, gear ratios and offsets, both directions. Limits map correctly for `direction: -1` and for linear joints.
- Both example profiles load. Every validation error names the file, the line and the field. A profile that maps an unknown joint or a channel twice is refused.
- `HardwareJoints` against an in-process FakeDevice: a commanded pose is reached within 1e-3 rad, and `read().q` equals FakeDevice's channel positions mapped back within 1e-9. An out-of-limit command sends nothing and raises. `qd_max` reaches the device as `vel_max`. Commands from 4 threads at once arrive in order per thread with no error.

### Module notes
**Owner:** `hardware.mapping`, `hardware.profiles`, `joints`. **Inputs /
outputs:** joint SI ⇄ actuator SI; profile YAML → validated profile; joint
commands → device messages, telemetry → `JointState`. **Depends on:** `model`,
`hardware.manager` (Phase 2). **Tests:** pytest, property-style round-trips,
FakeDevice in-process. **Protocol / HAL impact:** **this is the HAL boundary**
(ARCHITECTURE.md): mapping lives in the backend only, and the firmware
never sees robot geometry. No protocol change.

---

## Step 4: Backend, motion in hardware mode

### Tasks
- [x] **P3-T8** `session/`, `api/`: in hardware mode the session's joint source is `HardwareJoints`. `hw.enable` refuses while faults are latched or moving joints are unmapped. Otherwise it sends `CONFIGURE_JOINT`, then `ENABLE`, and sets the **speed cap to 25 %** (SAFETY rule 9). `hw.disable` and `hw.speed {fraction}` (0.05–1) are added. `hw.jog {joint, delta}`: at most ±5° or ±5 mm, enabled only, for wizard step ④. `hw.set_zero {joint, value?}` sends `SET_ZERO` (rule 8). `joints.command` and `ik.solve` move the hardware: targets outside the joint limits are refused with `OUT_OF_LIMITS`, and **targets that collide are refused with `COLLISION`** (rule 7), with the pairs. In hardware mode, `state` streams all the time at 30 Hz with `source: "hardware"`, the measured `q` and the commanded `q_cmd`. Leaving hardware mode, or losing control, sends `STOP disable`. Schemas, `messages.ts`, the contract examples and WEBSOCKET_API §5/§6 cover all of it.

### Acceptance
- Contract test: every new message round-trips through pydantic and the TS types.
- `hw.enable` with an unmapped joint → `HW_NOT_READY`; with a latched fault → the fault code; else FakeDevice sees `CONFIGURE_JOINT` per mapped channel, then `ENABLE`.
- After enable, the commanded speed is ≤ 25 % of the joint limit until `hw.speed`. A command outside the limits or one that collides (articulated arm, a known colliding pose from the v4 sweep) sends **nothing** to the device and returns the error.
- `hw.jog` of +5° on a 2-joint FakeDevice moves exactly that channel by `5° × gear × direction`; +6° is refused.
- In hardware mode, `state.q` follows FakeDevice's telemetry (mapped), and `q_cmd` is the last accepted target. Leaving hardware mode makes FakeDevice receive `STOP disable`.
- The simulation-mode behaviour and the Phase 2 tests are unchanged.

### Module notes
**Owner:** `session`, `api`. **Inputs / outputs:** WebSocket messages ⇄
`HardwareJoints` calls and state. **Depends on:** T7, `collision`.
**Tests:** pytest WebSocket tests against FakeDevice. **Protocol / HAL
impact:** adds `hw.enable`, `hw.disable`, `hw.speed`, `hw.jog`, `hw.set_zero`
and the `OUT_OF_LIMITS`, `COLLISION` and `HW_NOT_READY` error codes to the
WebSocket API (documented in WEBSOCKET_API.md). The device protocol is
unchanged.

---

## Step 5: UI, *Enable motors*, wizard step ④, ghost robot

### Tasks
- [x] **P3-T9** The hardware shell and viewer: an **Enable motors** button next to STOP (not shown until mapped, disabled with a reason while faults are latched, and needed again after every clear, reconnect or mode change), a speed control (25 % after enable), the joint sliders and IK unlocked in hardware mode once enabled, the **ghost robot** (translucent `--primary` at 25 %, at `q_cmd`, UI_DESIGN.md), and refusals (`OUT_OF_LIMITS`, `COLLISION`) in plain words. Playwright `hardware-motion.spec.ts`, in-process and pty: map → enable → IK move (the measured robot follows, the ghost leads) → FK slider → refused colliding target → speed cap → STOP → re-enable needed.
- [x] **P3-T10** Connect wizard step ④ "Test and enable": one row per mapped joint with **jog −5° / +5°** buttons (`hw.jog`). It shows the measured position change and asks "Did it move the right way?", with a quick **flip direction** if not. *Set zero here* (`hw.set_zero`). It ends with *Enable motors*. Unit tests with the fake client, and a Playwright `wizard-jog.spec.ts`.

### Acceptance
- Both Playwright specs pass in-process and on a pseudo-terminal; axe finds 0 violations on the new parts.
- STOP and `Space` still work in every new state; *Enable motors* is disabled, with the reason in plain words, while a fault is latched (the backend refuses it too).
- The ghost is drawn only in hardware mode, and matches `q_cmd` (checked through the viewer's test hook).
- The simulation-only app is unchanged: the self-test, app, sessions and Phase 2 hardware e2e tests still pass.

### Module notes
**Owner:** `frontend.ui`, `frontend.app`, `frontend.viewer`. **Inputs /
outputs:** `hw.*` and `state` messages ⇄ DOM and the 3D scene. **Depends on:**
T8 (and T10 on T8). **Tests:** Vitest with a fake client, Playwright with
FakeDevice. **Protocol / HAL impact:** none. The UI knows capabilities and
error codes, never board types (CLAUDE.md).

---

## Hardware tests (owner only)

Agents never flash a board or move a real motor. `docs/HARDWARE_TESTS.md`
(P3-T5) lists each bench test with its procedure from
[SAFETY.md §3](SAFETY.md#3-bench-test-procedure-for-new-hardware-phase-3):

| ID | Test | Needs |
|---|---|---|
| HT-1 | Flash `esp32_placeholder` (with the real pin map), connect, check `HELLO_ACK` and `CAPABILITIES` | the PCB facts |
| HT-2 | Jog ±5°: direction and scale match reality | HT-1 |
| HT-3 | Pull USB while moving: motion stops within `watchdog_ms`, `WATCHDOG` latched | HT-1 |
| HT-4 | Block the motor at low current: `FOLLOWING_ERROR` | HT-1 |
| HT-5 | Physical E-stop: power cut, `ESTOP` reported | HT-1 + E-stop wiring |
| HT-6 | The measured robot in the browser follows the real encoder | HT-2 |

The owner records each result in the status board as `HW_OK HT-n` or
`HW_FAIL HT-n <notes>`. An `HW_FAIL` becomes a fix task.

## What was built

Measured on `main` when the phase closed:

| Done-when item | Result |
|---|---|
| 1. Firmware native tests and ESP32 build | `pio test -e native`: 82 tests pass (protocol, channel, device). `pio run -e esp32_placeholder` builds with **0 warnings** in library code; CI fails on any new one |
| 2. Same device tests as FakeDevice | `backend/tests/device_conformance.py` passes against FakeDevice **and** the `native_device` build on a pseudo-terminal (CI job *native_device + device conformance*) |
| 3. Browser motion against FakeDevice | `hardware-motion.spec.ts` and `wizard-jog.spec.ts` pass in-process and on a pseudo-terminal; axe finds 0 violations |
| 4. Bench tests written | [HARDWARE_TESTS.md](HARDWARE_TESTS.md) HT-1…HT-6, waiting for the owner |

Decisions made during the phase:

- The firmware has its **own strict JSON reader** instead of ArduinoJson (P3-T1).
  ADR-0007 named ArduinoJson only as an example.
- **The first fault code stays** on a channel until `CLEAR_FAULT`; later faults
  are still reported and still act (DEVICE_PROTOCOL §6, P3-H2).
- Limits are compared **in double, before narrowing to float**, on the
  firmware, so a value at the limit is accepted and one just past it is
  refused, the same as FakeDevice (P3-H2).
- The placeholder E-stop input is **fail-safe**: a normally closed contact to
  GND, so a broken wire reads as "E-stop pressed" (P3-T5).
- *Enable motors* stays visible but disabled, with the reason, while a fault is
  latched (P3-T9), so a beginner sees why.

Helper tasks, outside the task board: **P3-H1** (#44: `json0.py` fixes,
queued motion dropped by STOP) and **P3-H2** (#51: the two firmware/FakeDevice
alignments above, ESP32 warnings, platform pinned to `espressif32@9.0.0`,
firmware docs).

## Follow-ups (not in Phase 3)

- The PCB facts, then bench tests HT-1…HT-6 by the owner (`NEEDS_HUMAN`).
- Check the **path** between two poses for collisions, not only the target.
- After STOP and re-enable, the joints go limp for a moment before holding.
  Hold position on enable instead.
- `hardware.spec.ts` and `hardware-motion.spec.ts` could also run against the
  `native_device` firmware build, not only FakeDevice.
- STM32, RP2040 and AVR ports, TCP transport, the conformance tool: Phase 4.
- Telemetry graphs, PID panel, step response: Phase 5.
- Homing with an index pulse or a switch (`AbzEncoder`): after the PCB facts are known.

## Risks

| Risk | Mitigation |
|---|---|
| The PCB facts never arrive | Placeholder board config, clearly marked. Everything else is tested on the PC build and FakeDevice. The phase closes 🟡 |
| The firmware and FakeDevice drift apart | One shared conformance suite runs against both (P3-T4). The Python codec's vectors drive the firmware's codec tests (P3-T1) |
| ArduinoJson doesn't reject duplicate keys or wrong types the way the protocol says | Happened: T1 wrote its own strict, zero-heap JSON reader instead, and the vector set covers every receiving rule |
| ESP32 toolchain download is slow in CI | Separate workflow, cached `~/.platformio`. Only P3-T5's files trigger it |
| Thread and event-loop mix-ups in `HardwareJoints` (the session handles messages in a worker thread) | One hand-over point (`call_soon_threadsafe`), tested from 4 threads (P3-T7) |
| Timing tests flake on CI | Injected clocks in native tests; tolerances as in Phase 2 for the pty runs |
| A motion bug moves a real motor unexpectedly | Agents never touch real hardware. Limits, collision and the speed cap are checked in the backend **and** limits again on the device. The bench procedure starts with the motor off the mechanism |

---

## Task board

Claim a task with `mkdir /home/den/Documents/RS-status/claims/<ID>` once
every task it depends on is MERGED. Edit only the files your task owns, plus
its tests. Docs listed with a task belong to that task. Any other doc is
updated by the coordinator when the phase closes.

| ID | Task | Files it owns | Depends on | Branch |
|---|---|---|---|---|
| P3-T1 | Firmware project + protocol v0 | `firmware/platformio.ini`, `firmware/README.md`, `firmware/.gitignore`, `firmware/lib/RoboSimDevice/library.json`, `firmware/lib/RoboSimDevice/src/protocol/*`, `firmware/test/test_protocol/*`, `firmware/test/vectors/*`, `tools/make_protocol_vectors.py`, `.github/workflows/ci.yml`, `docs/DEVELOPMENT.md` | — | feat/p3-t1-fw-protocol |
| P3-T2 | Firmware channel core + sim plant | `firmware/lib/RoboSimDevice/src/channel/*`, `firmware/lib/RoboSimDevice/src/sim/*`, `firmware/test/test_channel/*` | — | feat/p3-t2-fw-channel |
| P3-T3 | Firmware device | `firmware/lib/RoboSimDevice/src/RoboSimDevice.h`, `firmware/lib/RoboSimDevice/src/device/*`, `firmware/test/test_device/*` | T1, T2 | feat/p3-t3-fw-device |
| P3-T4 | PC build + shared conformance suite | `firmware/src/native_device/*`, `backend/tests/device_conformance.py`, `backend/tests/test_fake_device_conformance.py`, `backend/tests/test_firmware_native.py`, `.github/workflows/firmware.yml` | T3 | feat/p3-t4-fw-native |
| P3-T5 | ESP32 port (placeholder board) + bench tests | `firmware/lib/RoboSimDevice/src/boards/esp32/*`, `firmware/src/esp32_placeholder/*`, `.github/workflows/firmware-esp32.yml`, `docs/HARDWARE_TESTS.md` | T2, T3 | feat/p3-t5-fw-esp32 |
| P3-T6 | Mapping + hardware profiles | `backend/src/robotic_simulator/hardware/mapping.py`, `backend/src/robotic_simulator/hardware/profiles/*`, `profiles/*`, `docs/schema/hardware-profile-0.1.json`, `backend/tests/test_mapping.py`, `backend/tests/test_profiles.py`, `docs/HARDWARE_ABSTRACTION.md` | — | feat/p3-t6-mapping |
| P3-T7 | HardwareJoints | `backend/src/robotic_simulator/joints/hardware.py`, `backend/src/robotic_simulator/joints/__init__.py`, `backend/tests/test_hardware_joints.py` | T6 | feat/p3-t7-hw-joints |
| P3-T8 | Motion in hardware mode (WS) | `api/schemas.py`, `api/ws.py`, `session/robot_session.py`, `session/hardware.py`, `hardware/manager.py`, `frontend/src/api/messages.ts`, `backend/tests/contract/ws_examples.json`, `backend/tests/test_ws_motion.py`, `docs/WEBSOCKET_API.md`, `docs/SAFETY.md` | T7 | feat/p3-t8-ws-motion |
| P3-T9 | Enable, speed, ghost + e2e | `frontend/src/app/*`, `frontend/src/ui/hardwareShell.ts`, `frontend/src/ui/panels.ts`, `frontend/src/viewer/*`, `frontend/src/main.ts`, `frontend/index.html`, `frontend/src/styles.css`, `frontend/tests/unit/hardwareMotion.test.ts`, `frontend/tests/e2e/hardware-motion.spec.ts`, `docs/UI_DESIGN.md`, `docs/GETTING_STARTED.md` | T8 | feat/p3-t9-enable-ghost |
| P3-T10 | Wizard step ④: jog, direction, zero | `frontend/src/ui/connectWizard.ts`, `frontend/src/ui/connectWizard.css`, `frontend/tests/unit/connectWizard.test.ts`, `frontend/tests/e2e/wizard-jog.spec.ts` | T8 | feat/p3-t10-wizard-jog |

Paths under `api/`, `session/` and `hardware/` are in
`backend/src/robotic_simulator/`. `docs/HARDWARE_ABSTRACTION.md` belongs to
T6; T3 lists its §6 changes under "Requests" in its PR, and the coordinator
applies them when the phase closes. The coordinator owns this plan,
`docs/ROADMAP.md`, `docs/ARCHITECTURE.md`, `docs/README.md`, `README.md` and
`CLAUDE.md`.

**Waves:** T1, T2 and T6 start at once → T3 and T7 → T4, T5 and T8 → T9 and T10.
