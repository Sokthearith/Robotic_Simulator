# 🔌 Phase 2: Local hardware communication, the detailed plan

> **Why this phase exists:** Phase 1.5 made the simulator generic. Phase 2
> builds the path from the browser to a microcontroller: transports, the
> device protocol, a device client, and the UI to connect. Everything is
> built and tested against **FakeDevice**, a full protocol implementation in
> Python, so no real board is needed. Motion on hardware (mapping,
> `HardwareJoints`, enable and jog) is Phase 3.
>
> **Done when:** in the browser, against FakeDevice (in-process, and over a
> pseudo-terminal serial port), a user can list ports, connect, see the
> board's identity and capabilities, map joints to channels, watch the link
> status and telemetry, see an injected fault in the fault banner, clear it,
> press STOP, and disconnect. A Playwright test does exactly this. The backend
> collision check gives the same sweep counts as v4.

| Step | What | Status |
|---|---|---|
| 1 | Protocol v0 codec and transports | ✅ |
| 2 | FakeDevice and DeviceClient | ✅ |
| 3 | Device manager and the WebSocket hardware API | ✅ |
| 4 | Backend collision check | ✅ |
| 5 | Connect wizard, status bar, STOP, fault banner | ✅ |

Each task on the [task board](#task-board) is its own branch and pull request.
Each one leaves the app working.

**Decisions already made:** protocol v0 is JSON lines + CRC-16
([ADR-0007](adr/0007-device-protocol-v0-framing.md)); serial and device I/O
run on asyncio ([ADR-0008](adr/0008-serial-io-asyncio.md)).
Decided during the phase: `CAPABILITIES` may span several lines with `more`
([ADR-0009](adr/0009-capabilities-across-lines.md)); `WATCHDOG` latches like
every other fault (DEVICE_PROTOCOL §5/§6, SAFETY rule 3); motion on hardware
(`hw.enable`, `hw.jog`, mapping math, `HardwareJoints`) is Phase 3 and
answers `NOT_AVAILABLE`.
`legacy/v5/` has serial discovery, a device manager, a transport base and a
start screen on aiohttp. Port the **ideas** (VID/PID display hints, the
connection state machine, hot-plug), not the code.

**Layout** (new package `backend/src/robotic_simulator/hardware/`):

```
hardware/
  protocol/   crc.py, json0.py, messages.py, capabilities.py   codec: bytes ⇄ messages
  transports/ base.py, loopback.py, serial.py, pty.py          bytes in and out
  discovery.py                                                 serial ports + display hints
  devices/    client.py, fake.py                               behaviour on each side
  manager.py                                                   connected devices, ownership
```

Transport, protocol and device code stay separate (CLAUDE.md invariant).

---

## Step 1: Protocol v0 codec and transports

### Tasks
- [x] **P2-T1** `hardware/protocol/`: CRC-16/CCITT-FALSE; encode a message to `{json}*CRC\n`; a stream decoder that splits lines, drops bad-CRC lines (counted), passes `#` debug lines separately, and rejects lines over 512 bytes; typed message models for every type in [DEVICE_PROTOCOL.md §3](DEVICE_PROTOCOL.md#3-messages) with field validation; per-sender sequence counter (0–65535, wrapping) (#19, #20, #24)
- [x] **P2-T2** `hardware/transports/`: async `Transport` interface (`read`, `write`, `close`), `LoopbackTransport` (an in-memory pair, for tests), `SerialTransport` (asyncio serial); `hardware/discovery.py`: list ports with name, VID:PID, description and a display-only board hint (idea from `legacy/v5/backend/devices/board_hints.py`); add `pyserial`, the asyncio serial package and `pytest-asyncio` to `backend/pyproject.toml` (#18, #21)

### Acceptance
- CRC of `123456789` is `0x29B1` (the standard check value); 10,000 random valid messages round-trip through encode → decode unchanged
- Every single-bit flip in 1,000 encoded lines is detected (dropped and counted, never delivered)
- A 513-byte line is rejected; a line split across 1-byte reads decodes the same as a whole line
- `SerialTransport` passes 1,000 lines each way through a pseudo-terminal (`os.openpty`, Linux/macOS) with no loss
- Discovery returns the right hint for known VID:PIDs and `null` for unknown ones; nothing branches on the hint

### Module notes
**Owner:** `hardware.protocol`, `hardware.transports`. **Inputs / outputs:**
messages ⇄ bytes; bytes ⇄ a port. **Depends on:** pydantic (codec),
pyserial (serial). **Protocol / HAL impact:** implements protocol v0 framing
exactly as documented; no change to it.

---

## Step 2: FakeDevice and DeviceClient

### Tasks
- [x] **P2-T3** `hardware/devices/fake.py`: **FakeDevice**, the device side of protocol v0 in Python. N channels with simulated motors (position control with velocity and acceleration limits, first-order lag), telemetry at the requested rate, watchdog, limits, fault latch, `STOP` before queued messages, `NACK UNSUPPORTED_VERSION`, test hooks to inject faults (`FOLLOWING_ERROR`, `ENCODER`, `ESTOP`) and to drop or delay replies. A command line to run it on a pseudo-terminal (`python -m robotic_simulator.hardware.devices.fake --pty`) prints the port path, for UI work and the e2e test (#27, #30)
- [x] **P2-T4** `hardware/devices/client.py`: **DeviceClient**. `HELLO` → `HELLO_ACK`, `GET_CAPABILITIES`; version mismatch → clear error and disconnect; requests with ACK timeout and retries for idempotent messages only ([§5](DEVICE_PROTOCOL.md#5-reliability-rules)); heartbeat every `watchdog_ms / 3` when idle; callbacks for telemetry, faults and debug lines; link state `ok` / `degraded` / `lost` and round-trip time (#25, #29)

### Acceptance
- Handshake against FakeDevice over loopback completes in < 50 ms
- ACK timeout fires at 100 ms ± 20 ms; idempotent messages retry exactly 2 times, others never
- With no other traffic, heartbeats arrive every `watchdog_ms / 3` ± 10%; FakeDevice never reports `WATCHDOG` while the client runs
- When the client stops sending, FakeDevice reports `FAULT WATCHDOG` within `watchdog_ms` + 10% and stops its motors
- `STOP` queued behind 50 other messages is processed first
- FakeDevice telemetry at 100 Hz for 2 s gives 200 ± 4 frames
- A fault latches: motion commands are NACKed until `CLEAR_FAULT` and a new `ENABLE`

### Module notes
**Owner:** `hardware.devices`. **Inputs / outputs:** a `Transport` ⇄ typed
events (telemetry, fault, status). **Depends on:** `hardware.protocol`,
`hardware.transports`. **Protocol / HAL impact:** FakeDevice is the reference
for protocol behaviour until the firmware exists (Phase 3), and the target of
the conformance tool (Phase 4).

---

## Step 3: Device manager and the WebSocket hardware API

### Tasks
- [x] **P2-T5** `hardware/manager.py`: one registry of connected devices for the whole backend. `connect(transport spec)` (`serial`, or `fake` for an in-process FakeDevice), `disconnect` (sends `STOP` first), **one controller per device** with any number of read-only observers ([SAFETY.md](SAFETY.md) rule 10); **`STOP` is accepted from any session attached to the device**, controller or observer, because stopping is always safe, events fanned out to subscribers, `STOP` to every device on backend shutdown (rule 5) (#31)
- [x] **P2-T6** WebSocket hardware messages ([WEBSOCKET_API.md §5](WEBSOCKET_API.md#5-hardware--phase-2-motion--phase-3)): `hw.ports.list`, `hw.connect`, `hw.disconnect`, `hw.map` (validated against the robot's joints and the device's channels, stored in the session, no motion), `hw.stop` (handled ahead of anything queued), `hw.clear_fault`; server messages `hw.ports`, `hw.device`, `hw.status`, `hw.fault`, `hw.telemetry`. `session.set_mode: hardware` is accepted once a device is connected. `hw.enable`, `hw.disable` and `hw.jog` answer `error NOT_AVAILABLE` until Phase 3; add `NOT_AVAILABLE` to `ErrorCode`, `messages.ts` and the error table in WEBSOCKET_API.md §6. The session's `state` message carries the backend collision result (from P2-T7). Pydantic schemas, `messages.ts` types and the contract examples cover every new message (#32)

### Acceptance
- Contract test: every `hw.*` message round-trips through pydantic and the TS types
- Two WebSocket clients: the first to connect a device controls it; the second gets `HW_BUSY` for control messages and still receives `hw.status` and `hw.telemetry`
- An observer's `hw.stop` is **not** refused: it reaches FakeDevice like the controller's
- Closing the controlling WebSocket, `hw.disconnect` and backend shutdown each make FakeDevice receive `STOP` (tested)
- `hw.stop` reaches FakeDevice within 20 ms while 200 telemetry frames per second are streaming
- `state.collision` is filled for every robot file; `hw.enable` / `hw.jog` are refused with `NOT_AVAILABLE`

### Module notes
**Owner:** `hardware.manager`, `session`, `api`. **Inputs / outputs:** WebSocket
messages ⇄ device events. **Depends on:** `hardware.devices`, `collision`.
**Protocol / HAL impact:** adds the `hw.*` WebSocket messages as documented;
the device protocol is unchanged.

---

## Step 4: Backend collision check

### Tasks
- [x] **P2-T7** `collision/`: the v4 sampled-surface interference check (`frontend/src/collision/`) ported to Python and driven by the robot description: parts with `collide: true`, `collision.ignore_adjacent`, `ignore_pairs`, `floor`. A pure function `check(model, fk) → CollisionReport(ok, pairs)` (vectorised with numpy). A baseline `backend/tests/golden/v4_interference.json` recorded from the TypeScript check by a Vitest test, like `v4_parts.json` (#22)

### Acceptance
- On the v4 joint sweep, the backend finds the same colliding pairs as v4 (checked against the v4 self-test report, `legacy/v4/robot_visualizer_4_selftest.json`, directly; the TypeScript baseline is now recorded from the generic rig, which `buildRobot.test.ts` shows samples the same as v4): **17 pair types over 5,832 poses** for the articulated arm and **0 over 1,050** for the SCARA ([V4_AUDIT.md](V4_AUDIT.md))
- On 500 random poses per robot, the pair sets equal the TypeScript check's exactly
- One check of the 6-DOF arm takes < 5 ms median (it runs on every state update)

### Module notes
**Owner:** `collision`. **Inputs / outputs:** model + `FkResult` → colliding
pairs. **Depends on:** `model`, `kinematics.fk`, numpy. **Protocol / HAL
impact:** none; it gates hardware commands from Phase 3 (SAFETY.md rule 7).

---

## Step 5: Connect wizard, status bar, STOP, fault banner

### Tasks
- [x] **P2-T8** `frontend/src/ui/connectWizard.ts`: the 4-step wizard from [UI_DESIGN.md](UI_DESIGN.md): ① choose a port (Refresh, "Don't see your board?" help, plus *Simulated device* for FakeDevice) → ② identify (board, firmware, channels from `hw.device`) → ③ map joints to channels (pre-filled from the robot file's `hardware` block, sent as `hw.map`) → ④ test and enable, shown as "arrives in Phase 3". A self-contained component, driven through the `api/ws.ts` client and unit-tested with a fake client (#34)
- [x] **P2-T9** The hardware shell: the `Simulate | Hardware` mode switch opens the wizard; the status bar shows mode, link and RTT, telemetry rate and fault count; a **STOP** button (red, 44 px, `Space`) that is never disabled while a device is connected; a fault banner (`role="alert"`, plain words + the code, *Clear fault*); wiring in `main.ts` and the app controller; a Playwright test of the whole "Done when" flow against FakeDevice (`ui/hardwareShell.ts` draws `app/hardware.ts`; `tests/e2e/hardware.spec.ts`; the fault is injected through the `--pty` FakeDevice's stdin, #35)

### Acceptance
- The Playwright hardware test passes against an in-process FakeDevice **and** against FakeDevice on a pseudo-terminal serial port
- STOP is reachable by `Space` and by click in every hardware state, in the controlling tab **and** in observer tabs, and sends `hw.stop`
- Axe (or the UI_DESIGN.md accessibility checklist) passes for the wizard, banner and status bar
- The simulation-only app is unchanged: the self-test and existing e2e tests still pass

### Module notes
**Owner:** `frontend.ui`, `frontend.app`. **Inputs / outputs:** `hw.*`
messages ⇄ DOM. **Depends on:** `frontend.api`. **Protocol / HAL impact:**
none. The UI knows capabilities only, never board types (CLAUDE.md).

---

## Follow-ups (not in Phase 2)

- Asyncio serial on Windows is untested
  ([ADR-0008](adr/0008-serial-io-asyncio.md)).
- Rejecting colliding hardware targets is Phase 3
  ([SAFETY.md](SAFETY.md) rule 7).
- `tcp` devices are Phase 4.
- Two small mismatches in Accepted ADRs, noted here rather than edited:
  [ADR-0007](adr/0007-device-protocol-v0-framing.md) says the device lists
  its encodings in `HELLO`; it is `HELLO_ACK`
  ([DEVICE_PROTOCOL.md §3](DEVICE_PROTOCOL.md#3-messages)).
  [ADR-0008](adr/0008-serial-io-asyncio.md) says a session owns the client;
  the backend-wide `DeviceManager` does.

## Hardware tests

None are needed: Phase 2 has no firmware. The serial path is tested with
FakeDevice on a pseudo-terminal. The first real-board tests come in Phase 3
([SAFETY.md §3](SAFETY.md#3-bench-test-procedure-for-new-hardware-phase-3)).

## Risks

| Risk | Mitigation |
|---|---|
| Timing tests flake on a loaded CI machine | Tolerances in the acceptance list; time-sensitive tests use FakeDevice over loopback, not real time where avoidable |
| asyncio serial behaves differently on Windows | Linux and macOS are tested in Phase 2; Windows is noted in ADR-0008 for later |
| The WebSocket handler grows too large | Hardware messages go to `session/hardware.py`; `ws.py` only routes |
| FakeDevice drifts from what the firmware will do | FakeDevice follows DEVICE_PROTOCOL.md exactly; Phase 3 firmware and the Phase 4 conformance tool are checked against the same tests |
| Scope creep into motion on hardware | Enable, jog, mapping math and `HardwareJoints` are Phase 3. They answer `NOT_AVAILABLE` here |

---

## Task board

Claim a task with `mkdir /home/den/Documents/RS-status/claims/<ID>` once every
task it depends on is MERGED. Edit only the files your task owns, plus its
tests. Docs listed with a task belong to that task; any other doc is updated
by the coordinator when the phase closes.

| ID | Task | Files it owns | Depends on | Branch |
|---|---|---|---|---|
| P2-T1 | Protocol v0 codec | `backend/src/robotic_simulator/hardware/__init__.py`, `hardware/protocol/*`, `backend/tests/test_protocol_json0.py`, `docs/DEVICE_PROTOCOL.md` | — | feat/p2-t1-codec |
| P2-T2 | Transports and port discovery | `hardware/transports/*`, `hardware/discovery.py`, `backend/pyproject.toml`, `backend/tests/test_transports.py`, `backend/tests/test_discovery.py` | — | feat/p2-t2-transports |
| P2-T3 | FakeDevice | `hardware/devices/__init__.py`, `hardware/devices/fake.py`, `backend/tests/test_fake_device.py` | T1, T2 | feat/p2-t3-fake-device |
| P2-T4 | DeviceClient | `hardware/devices/client.py`, `backend/tests/test_device_client.py` | T1, T2 | feat/p2-t4-client |
| P2-T5 | Device manager | `hardware/manager.py`, `backend/tests/test_hw_manager.py`, `docs/HARDWARE_ABSTRACTION.md` | T3, T4 | feat/p2-t5-manager |
| P2-T6 | WebSocket hardware API | `api/schemas.py`, `api/ws.py`, `api/app.py`, `session/robot_session.py`, `session/hardware.py`, `frontend/src/api/messages.ts`, `frontend/src/api/ws.ts`, `backend/tests/contract/ws_examples.json`, `backend/tests/test_ws_hardware.py`, `docs/WEBSOCKET_API.md` | T5, T7 | feat/p2-t6-ws-hw |
| P2-T7 | Backend collision check | `backend/src/robotic_simulator/collision/*`, `backend/tests/test_collision.py`, `backend/tests/golden/v4_interference.json`, `frontend/tests/unit/v4Interference.test.ts`, `docs/SAFETY.md` (rule 7) | — | feat/p2-t7-collision |
| P2-T8 | Connect wizard component | `frontend/src/ui/connectWizard.ts`, `frontend/src/ui/connectWizard.css`, `frontend/tests/unit/connectWizard.test.ts` | T6 | feat/p2-t8-wizard |
| P2-T9 | Hardware shell and e2e | `frontend/src/main.ts`, `frontend/src/app/*`, `frontend/src/ui/statusBar.ts`, `frontend/src/ui/faultBanner.ts`, `frontend/src/ui/stopButton.ts`, `frontend/src/styles.css`, `frontend/index.html`, `frontend/package.json`, `frontend/tests/e2e/hardware.spec.ts`, `frontend/playwright.config.ts`, `docs/UI_DESIGN.md` | T6, T8 | feat/p2-t9-hw-shell |

Paths under `hardware/`, `api/` and `session/` are in
`backend/src/robotic_simulator/`. The coordinator owns this plan,
`docs/ROADMAP.md` and `docs/ARCHITECTURE.md`.
