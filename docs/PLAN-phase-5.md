# 📈 Phase 5: Control and analysis, the detailed plan

> **Status: 🟡 done in simulation, bench tests pending** (closed 2026-12-08).
> Every task and fix is merged; see [Results](#results). The owner's bench
> tests [HT-10…HT-15](HARDWARE_TESTS.md) wait for the owner.

> **Why this phase exists:** Phases 2–4 connect a device, move it safely and
> follow what it can do. Phase 5 lets a user **look inside the control loop**:
> live graphs of target, position and error, a **PID panel** that changes
> gains with the motor running, a **step test** with overshoot and settling
> time, **tracking error**, **filters** (low-pass, Kalman), **recordings with
> CSV export** and **system identification**. All of it is built and tested
> against FakeDevice with simulated motor dynamics. It also brings the
> owner's real drive, an **MKS ODrive Mini over CAN** from an ESP32, into the
> firmware library, tested on the PC against a simulated ODrive, with a
> **simple Arduino API** on top (like the owner's DCLabRobot library).
> Phase 6 ([PLAN-phase-6.md](PLAN-phase-6.md)) runs at the same time; the two
> plans share no file (see [Shared files](#shared-files-with-phase-6)).
>
> **Done when:**
> 1. In the browser (Advanced mode), the telemetry dock graphs target,
>    position and error of every mapped joint live (10 s window, ≤ 100 Hz),
>    with Pause (`P`), zoom, values as text and **Export CSV**. Playwright
>    does this against FakeDevice.
> 2. A user changes a joint's gains in the PID panel **with the motors on**,
>    runs a step test and sees rise time, overshoot, settling time and
>    steady-state error. On FakeDevice, a high `ki` (10×) gives > 10 % overshoot
>    and the documented gains give < 5 %; Playwright checks both. (Through the
>    ramped step of ADR-0013 a high `kp` only follows the ramp more closely:
>    the overshoot check uses `ki`, coordinator decision 2026-12-08.)
> 3. A recording of 10 s at 500 Hz × 2 channels downloads as CSV and reads
>    back equal (10,000 rows, values to 1e-9).
> 4. System identification recovers a simulated plant's `K` and `τ` within
>    5 % (noise at 30 dB SNR), and the Kalman velocity estimate beats the
>    finite difference by ≥ 3× in RMS error on the same noisy data.
> 5. The v0 telemetry bandwidth is **measured**, and the binary protocol v1
>    is planned or deferred by that number (below).
> 6. The `RoboSimDevice` library drives an ODrive over CAN (TWAI and
>    MCP2515 back ends): its native tests pass against a simulated ODrive, the
>    conformance suite passes against `native_device --odrive` (pty and TCP),
>    and `esp32_odrive` builds with 0 library warnings. Bench tests for the
>    owner's ODrive bench are written and wait for the owner.
> 7. A 6-line sketch (`#include <RoboSim.h>`, `robot.addJoint("base",
>    ODrive(can, 2))`, `robot.begin(Serial, 921600)`, `robot.update()`)
>    builds for the ESP32 and, natively against the simulated ODrive, passes
>    the conformance suite.

| Step | What | Status |
|---|---|---|
| 1 | Contracts and stubs (merged first) | ✅ P5-T1 |
| 2 | Analysis math: step metrics, tracking error, filters, system identification | ✅ P5-T2, P5-T3 |
| 3 | Live gains and simulated dynamics (FakeDevice, firmware) | ✅ P5-T4, P5-T9 (+ P5-H1) |
| 4 | Recordings, CSV and the tuning API | ✅ P5-T5, P5-T6 |
| 5 | UI: telemetry dock and tuning panel | ✅ P5-T7, P5-T8 (+ P5-H2, P5-H4) |
| 6 | ODrive over CAN (simulated ODrive, channel driver, ESP32 env) and the simple Arduino API | 🟡 P5-T10, P5-T11, P5-T12 done in simulation (+ P5-H3, P5-H5); bench tests HT-10…HT-15 pending |

Each task on the [task board](#task-board) is its own branch and pull request,
and each one leaves the app working.

**Decisions** (settled before PLAN_READY, by the owner's delegation of
2026-12-08; the owner may overrule any of them):

| # | Question | Decision |
|---|---|---|
| 1 | How do gains reach a running device? | [ADR-0011](adr/0011-live-gain-tuning.md): a new v0 message **`SET_GAINS {ch, gains}`**, allowed while enabled, offered with `features: pid_tuning`; each channel lists its gain names in `CAPABILITIES` (`gains`) |
| 2 | Where is telemetry recorded and analysed; what reaches the browser; file format; libraries | [ADR-0012](adr/0012-telemetry-recording-and-analysis.md): backend ring buffer (60 s) and recordings; `hw.telemetry` to the browser ≤ 100 Hz; CSV over `GET /api/recordings/{id}.csv`; pure numpy (no scipy); sysid models FOPDT and `K/(s(τs+1))` |
| 3 | What is a step test? | [ADR-0013](adr/0013-step-test-through-the-motion-path.md): `hw.step` = a jog through the normal motion path (all SAFETY.md checks) with a recording; metrics against the target and the device's setpoint. No raw device-side step (it would bypass SAFETY.md rule 2) |
| 4 | How does the ESP32 drive an ODrive? | [ADR-0014](adr/0014-odrive-can-channel.md): an `ODriveChannel` whose loop runs on the ODrive; `ICanBus` with `TwaiCanBus` and `Mcp2515CanBus`; `SimCanBus` + `SimODrive` for tests; new fault code `DRIVER` |
| 5 | Graph library | **uPlot**, already chosen in [UI_DESIGN.md](UI_DESIGN.md) §7; installed with npm (no CDN) |
| 6 | Binary protocol v1 | **Decided by measurement** (P5-T9). v1 goes into the Phase 6 plan only if v0 can't carry **500 Hz × 2 channels × `pos, vel, err`** in ≤ 50 % of a 921,600 baud link; otherwise it stays 🔮. **Measured (P5-T9): 73 %**, so v1 is in Phase 6, Step 7 ([ADR-0020](adr/0020-binary-protocol-v1.md)) |
| 7 | A simple Arduino API like DCLabRobot's | [ADR-0015](adr/0015-simple-arduino-api.md): **Phase 5** (owner, 2026-12-08). A thin builder over `RoboSimDevice` (`RoboSim.h`, `robot.addJoint`, `robot.update`); gear ratio and limits stay on the host (robot file, mapping), so there is one place for each |
| 8 | Per-joint hardware setup UI, D-H parameters, kinematic diagram, robot editor | **Phase 6** ([PLAN-phase-6.md](PLAN-phase-6.md)), in parallel. Phase 5 adds an example hardware profile for the owner's bench |

No SAFETY.md rule changes in this phase. Protocol v0 gains `SET_GAINS`, the
`gains` capability field and the `DRIVER` fault code, all additive
(ADR-0011, ADR-0014).

```mermaid
flowchart LR
    subgraph Browser
        DOCK["Telemetry dock<br/>(uPlot, ≤ 100 Hz)"]
        TUNE["Tuning panel<br/>gains · step · recordings · sysid"]
    end
    subgraph Backend [Python backend]
        SH["session/hardware.py<br/>hw.gains · hw.step · hw.record.* · analysis.*"]
        REC["telemetry/recorder.py<br/>ring buffer 60 s"]
        AN["analysis/<br/>step · tracking · filters · sysid"]
        CSV["GET /api/recordings/{id}.csv"]
        SH --> REC --> AN
        REC --> CSV
    end
    subgraph Device
        FAKE["FakeDevice<br/>PID + DC-motor plant"]
        FW["RoboSimDevice<br/>SET_GAINS"]
        OD["ODriveChannel → CAN → ODrive<br/>(SimODrive in tests)"]
    end
    DOCK <-->|hw.telemetry| SH
    TUNE <-->|WebSocket| SH
    TUNE -->|download| CSV
    SH <-->|"protocol v0 (+SET_GAINS)"| FAKE
    SH <-->|"protocol v0"| FW
    FW --- OD
```

**Layout** (new):

```
backend/src/robotic_simulator/
  analysis/        types.py, step.py, tracking.py, filters.py, sysid.py   (pure, numpy)
  telemetry/       recorder.py (ring buffer, recordings), csv.py
  api/recordings.py                GET /api/recordings/{id}.csv
  hardware/devices/sim_plant.py    DC-motor plant + PID for FakeDevice
frontend/src/ui/graphs/            telemetry dock (uPlot)
frontend/src/ui/tuning/            PID panel, step test, recordings, sysid
firmware/lib/RoboSimDevice/src/
  can/ICanBus.h                    one interface for every CAN back end
  RoboSim.h, easy/                 the simple Arduino API (robot.addJoint, robot.update)
  odrive/                          CanSimple codec, ODriveChannel
  sim/SimCanBus.*, sim/SimODrive.* the simulated bus and ODrive
  boards/esp32/can/                TwaiCanBus, Mcp2515CanBus
firmware/src/esp32_odrive/         the ESP32 → CAN → ODrive app
firmware/lib/RoboSimDevice/examples/  Arduino IDE examples of the simple API
profiles/esp32_odrive_can.example.yaml
```

---

## Step 1: Contracts and stubs

### Tasks
- [x] **P5-T1** Everything shared, **for Phase 5 and Phase 6**, in one small
  PR merged first, so no two tasks in either plan edit the same file:
  - WebSocket messages (schemas, `messages.ts`, contract examples both
    sides, WEBSOCKET_API §5/§6): `hw.telemetry_rate {device, hz}`,
    `hw.gains {joint, gains}` → `hw.gains {joint, device, channel, gains}`,
    `hw.record.start {seconds?}` / `hw.record.stop {}` → `hw.recording`,
    `hw.step {joint, delta}` → `hw.step_result {joint, recording, metrics,
    series}`, `analysis.filter {recording, joint, field, kind, params}` →
    `analysis.series`, `analysis.sysid {recording, joint, model}` →
    `analysis.model`. `hw.device` capabilities carry `gains`. `hw.telemetry`
    documented as ≤ 100 Hz to the browser.
  - **Phase 6's types in `messages.ts`** (listed in PLAN-phase-6 Step 1):
    the `mesh` shape, a joint's `dh`, and the editor REST bodies.
  - DEVICE_PROTOCOL: `SET_GAINS` (§3, §5 retries), `gains` in §4, `DRIVER`
    in §6. The Python codec's message type for `SET_GAINS` and the `DRIVER`
    fault code (`hardware/protocol/messages.py`, `json0.py`) with a
    round-trip test (the firmware enum gets `DRIVER` in P5-T9).
  - `hw.gains` takes `confirm?: bool`, and a new error code
    **`CONFIRM_NEEDED`** (a gain more than 10× its current value, P5-T6).
  - Stubs with the final signatures, raising `NotImplementedError`:
    `analysis/types.py` (`Series`, `StepMetrics`, `TrackingError`,
    `ModelFit`, `Recording`), `analysis/__init__.py`, `telemetry/__init__.py`
    (`Recorder` protocol), `api/recordings.py` (router answering 501), and
    for Phase 6 an empty `api/editor/__init__.py` (`router = APIRouter()`);
    both routers included in `api/app.py`.
  - The TS half of the contract test for the new messages goes in a **new**
    file, `frontend/tests/unit/wsContract.p5.test.ts` (P4-T9 owns
    `frontend/tests/unit/*` until it merges).
  - Frontend: `uplot` in `package.json` (+ lock), empty mount points for the
    dock and the tuning panel in `index.html` and `main.ts`
    (`ui/graphs/index.ts`, `ui/tuning/index.ts` exporting no-op `mount`
    functions), and a "Robot editor" link to `/editor.html` in the header
    (the page itself is Phase 6's). New UI CSS goes in its own files
    (`ui/graphs/graphs.css`, `ui/tuning/tuning.css`), never `styles.css`.
  - Firmware: `can/ICanBus.h` (the interface only) and the `esp32_odrive`
    and `esp32_easy_example` envs in `platformio.ini` (TWAI by default,
    MCP2515 by a build flag; `autowp-mcp2515` pinned to a version), plus the
    native test envs' filters for the new test folders. Each env gets a
    placeholder `main.cpp` (`firmware/src/esp32_odrive/main.cpp`,
    `firmware/src/esp32_easy_example/main.cpp`: the ESP32 placeholder app),
    which P5-T11 and P5-T12 own after T1.

### Acceptance
- The contract test round-trips every new message through pydantic and the
  TS types; `SET_GAINS` round-trips through the Python codec with a real CRC.
- Every check in CLAUDE.md passes; the app behaves exactly as before (stubs
  are unreachable: no request uses them yet, or they answer `NOT_AVAILABLE`).
- `pio run -e esp32_odrive` builds (the env compiles the placeholder app
  until P5-T11 fills it).

### Module notes
- **Owner:** coordinator-style task (one window). **Protocol:** additive
  v0 changes, documented here first. **HAL:** `ICanBus` is new.

## Step 2: Analysis math

### Tasks
- [x] **P5-T2** `analysis/step.py`: `step_metrics(t, y, target, start, *,
  band=0.02)` → rise time (10–90 %), overshoot %, settling time (2 % band),
  steady-state error, peak time; `analysis/tracking.py`: tracking error
  (RMS, max, mean absolute) between the device setpoint (`pos + err`) and
  `pos`; `analysis/filters.py`: first-order low-pass (cutoff in Hz,
  zero-phase option for recordings), and a constant-velocity Kalman filter
  for position → (position, velocity), with `q`, `r` and a helper that picks
  `r` from the encoder resolution. All pure: numpy arrays in, numpy arrays
  or dataclasses out.
- [x] **P5-T3** `analysis/sysid.py`: fit (a) first order plus dead time on
  velocity, `K/(τs+1)·e^(−θs)`, and (b) the DC-motor position model
  `K/(s(τs+1))`, by linear least squares on a discretised ARX form, from a
  recording's input (`out` or the commanded velocity) and output. Returns
  the parameters, their units, R² and the simulated model response for
  overlay. Refuses short or flat data with a plain reason.

### Acceptance
- **Step metrics** on analytic second-order responses (ζ = 0.2, 0.5, 0.7, 1.0;
  ωn = 10 rad/s, 1 kHz samples): overshoot within 0.5 % of
  `exp(−πζ/√(1−ζ²))`, settling and rise time within one sample of the
  closed-form response evaluated on a 1 µs grid; a response that never settles reports `settling_time =
  None`, not a number.
- **Filters:** the low-pass attenuates a tone at 10× cutoff by ≥ 19 dB; the
  Kalman velocity's RMS error on a noisy ramp-and-sine (σ = 1 encoder count)
  is ≤ ⅓ of the finite difference's.
- **System identification:** on simulated data from known plants (K, τ, θ)
  with noise at 30 dB SNR, K and τ within 5 %, θ within 2 samples, R² >
  0.95; on 20 random plants, all within these bounds.
- Each function runs on 30,000 samples in < 50 ms.

### Module notes
- **Owner:** `analysis` (new). **In:** numpy arrays (SI units), **out:**
  dataclasses. **Depends on:** numpy. **Tests:** `test_analysis_*.py` with
  closed-form references. **Protocol/HAL:** none.

## Step 3: Live gains and simulated dynamics

### Tasks
- [x] **P5-T4** FakeDevice motor dynamics: `hardware/devices/sim_plant.py`
  with a DC-motor plant (`J θ̈ = k·u − b θ̇ − friction`, output saturation,
  encoder quantisation, optional measurement noise) driven by a PID with
  anti-windup and derivative on measurement, stepped at 1 kHz. FakeDevice
  uses it when a channel is configured with `pid` (the old first-order lag
  stays the default, so every existing test is unchanged). It advertises
  `pid_tuning` and `gains: ["kp","ki","kd","i_max"]`, answers `SET_GAINS`
  (ADR-0011 rules, including `NACK INVALID` for unknown names or negative
  values), streams `out` as the real controller output, and keeps
  `max_telemetry_hz` 500. Documented default gains that give < 5 %
  overshoot; a CLI `--plant` option for the pty/TCP modes. The `SET_GAINS`
  device checks go in a **new** shared file, `backend/tests/gains_checks.py`
  (accepted enabled, unknown name, negative value, a device without
  `pid_tuning`), run against FakeDevice by `test_fake_gains.py`; they don't
  touch `device_conformance.py`, which P4-T10 is moving into
  `conformance/` (folding them into the conformance tool is a follow-up).
- [x] **P5-T9** Firmware `SET_GAINS` and the bandwidth measurement:
  decoder and handler in the library (`protocol/`, `device/`, `channel/`),
  the `DRIVER` fault code in the firmware enum, `ChannelInfo` gains names,
  `pid_tuning` in `features` when at least one channel has a tunable controller
  (each such channel lists its `gains`, DEVICE_PROTOCOL §4);
  `PidController::setGains` keeps the integrator, clamped. **The
  delegating-channel hook** for P5-T11: `Device` drives channels through an
  `IChannel` interface (configure, enable, target, stop, tick, status,
  gains by name) that the existing `Channel` implements, so a channel whose
  loop runs elsewhere (the ODrive) can implement it without changing
  `channel/`. Vectors from the Python codec. Then **measure v0**: bytes per
  `TELEMETRY` line for 1–7 channels × 1–5 fields from `native_device`, the
  highest rate each fits in 50 % of 921,600 baud and of a TCP link, written
  to `docs/DEVICE_PROTOCOL.md` §8 with the v1 verdict (decision 6).

### Acceptance
- FakeDevice: with `kp` doubled from the default the step overshoot is
  > 10 %; with the defaults < 5 %; `SET_GAINS` while enabled changes the
  response without a jump in the target (`err` continuous) or a fault.
- The conformance suite still passes against FakeDevice (pty, TCP) and
  `native_device`. `gains_checks.py` passes against FakeDevice (P5-T4);
  the firmware's `SET_GAINS` rules pass as native C++ tests (P5-T9); the
  same `gains_checks.py` against `native_device` runs in P5-T11's
  `test_firmware_gains.py` (it needs both).
- `pio test -e native` still passes (≥ the Phase 4 count) plus the new
  `SET_GAINS` tests; the ports still build with 0 warnings.
- The bandwidth table is in DEVICE_PROTOCOL §8 with the verdict.

### Module notes
- **P5-T4 owner:** `hardware.devices` (FakeDevice). **P5-T9 owner:**
  firmware library. **Protocol:** implements ADR-0011. **HAL:**
  `IController::setGains` keeps its signature; `ChannelInfo` gains `gains`.

## Step 4: Recordings, CSV and the tuning API

### Tasks
- [x] **P5-T5** `telemetry/recorder.py`: a per-device ring buffer (60 s,
  numpy-backed, appends in O(1)), recordings cut from it (the last 20 kept,
  ≤ 60 s each), with joint names, mapping, gains and rate. `telemetry/csv.py`
  and `api/recordings.py`: `GET /api/recordings/{id}.csv` in the ADR-0012
  format (ids come from `hw.recording`; no list endpoint). Reading back a
  CSV gives the same numbers.
- [x] **P5-T6** The session API (`session/hardware.py`, `hardware/manager.py`,
  `hardware/devices/client.py`): `hw.telemetry_rate` (≤
  `max_telemetry_hz`, else `NOT_SUPPORTED`); `hw.gains` (controller only; a value more than 10× the current one, or
  non-zero where it was 0 for `kp`/`pos_gain`, answers `CONFIRM_NEEDED`
  unless `confirm: true`, so a typo like 400 for 4 needs a second click;
  `NOT_SUPPORTED` without `pid_tuning` or with a name the channel doesn't
  list, nothing sent); the browser stream capped at 100 Hz (newest frame
  wins) while the recorder gets every frame; `hw.record.start/stop`;
  `hw.step` (ADR-0013: the same checks as `hw.jog`, then record until the
  joint settles or 3 s, then `step_metrics` and tracking error);
  `analysis.filter`, `analysis.sysid`. Series sent to the browser are
  decimated to ≤ 2,000 points.

### Acceptance
- `hw.step` on FakeDevice (2 joints, PID plant): metrics within 5 % of the
  same metrics computed offline from the CSV; refused like `hw.jog` when the
  motors are off, the delta is over 5° / 5 mm, or the path collides
  (FakeDevice receives nothing).
- `hw.gains {kp: 10× current}` → `CONFIRM_NEEDED`, nothing sent; with
  `confirm: true` it is sent.
- `hw.gains` while enabled → `SET_GAINS` reaches FakeDevice and the next
  step's overshoot changes as in Step 3; `hw.gains` from a watching tab →
  `HW_BUSY`; on a device without `pid_tuning` → `NOT_SUPPORTED`.
- At 500 Hz device telemetry, the browser receives ≤ 100 `hw.telemetry` per
  second per device, and the recording has ≥ 99 % of the device's frames.
- A 10 s × 500 Hz × 2 channel recording → CSV → back: 10,000 rows, equal to
  1e-9; the endpoint answers in < 500 ms.
- Phase 2–4 tests still pass.

### Module notes
- **P5-T5 owner:** `telemetry` (new) and the recordings route. **P5-T6
  owner:** `session`, `hardware.manager`, `hardware.devices.client`. **In:**
  WebSocket requests, `TelemetryFrame`s; **out:** messages, recordings.
  **Protocol:** sends `SET_TELEMETRY` and `SET_GAINS`. **HAL:** none.

## Step 5: UI, telemetry dock and tuning panel

### Tasks
- [x] **P5-T7** `ui/graphs/`: the bottom dock (Advanced mode only, collapsed
  by default, resizable), one uPlot chart per selected joint: target dashed,
  position solid, error in its own small chart, each signal with its own
  dash style and colour; current values as text beside the legend; Pause /
  Resume (`P`), zoom, **Export CSV** of the visible window (client-side,
  same columns as ADR-0012), the empty state from UI_DESIGN §2. Only fields
  the device streams are offered (`cur` only if listed). UI_DESIGN.md §7.
  (#84; it also added the Basic / Advanced switch the dock needs:
  `frontend/index.html`, `frontend/src/main.ts` and a new
  `frontend/src/ui/viewMode.ts`, which the tuning panel and Phase 6 reuse.)
- [x] **P5-T8** `ui/tuning/`: the PID panel (fields from the channel's
  `gains`, hidden without `pid_tuning`; Apply sends `hw.gains`; the last
  applied values shown; a `CONFIRM_NEEDED` answer opens a confirm dialog
  naming the old and new value), the step test (delta, Run, the result chart with
  the input ramp, and the metrics in plain words: "overshoot 12 % (the joint
  went 0.6° past the target)"), recordings (Record / Stop, list, Download
  CSV), and system identification (choose model, Fit, parameters with units
  and R², the model's curve over the data). GETTING_STARTED.md: "Tune a
  joint".

### Acceptance
- Playwright `telemetry-graphs.spec.ts` (FakeDevice): the dock shows ≥ 2 s of
  data after enabling; Pause freezes it and the values stay readable; Export
  CSV downloads a file whose header and row count match; median chart
  update < 8 ms (`performance.now` around `setData`).
- Playwright `tuning.spec.ts` (FakeDevice with the PID plant): set a high
  `ki` (10×), run a step → overshoot > 10 % shown; restore the defaults → < 5 %;
  record 2 s and download the CSV; fit the position model → R² shown.
- axe: 0 violations in the dock and the panel; every control reachable by
  keyboard; Basic mode shows neither.
- The UI code names no board, driver or gain type (it reads the names from
  capabilities).

### Module notes
- **Owners:** `frontend.ui.graphs`, `frontend.ui.tuning`. **In:**
  `hw.telemetry`, `hw.device`, tuning replies; **out:** WebSocket requests.
  **Depends on:** uPlot. **Protocol/HAL:** none.

## Step 6: ODrive over CAN

### Tasks
- [x] **P5-T10** The simulated CAN side: `odrive/CanSimple.{h,cpp}` (the
  ODrive 0.5.x CANSimple frames used: `Heartbeat` 0x01, `Set_Axis_State`
  0x07, `Get_Encoder_Estimates` 0x09, `Set_Controller_Mode` 0x0B,
  `Set_Input_Pos` 0x0C, `Set_Input_Vel` 0x0D, `Get_Iq` 0x14,
  `Get_Vbus_Voltage` 0x17, `Clear_Errors` 0x18, `Set_Pos_Gain` 0x1A,
  `Set_Vel_Gains` 0x1B; arbitration id `node_id << 5 | cmd`;
  little-endian floats), `sim/SimCanBus.*` (an in-memory bus with frame
  log, drop and delay injection) and `sim/SimODrive.*` (one axis: states
  IDLE / CLOSED_LOOP, trapezoidal trajectory, a cascaded position/velocity
  loop on a motor model, heartbeats every 100 ms, axis errors on demand).
  Native tests against frame examples taken from the ODrive 0.5 CANSimple
  documentation and from `legacy/v6/firmware/DCLabRobot` (read, not
  edited).
- [x] **P5-T11** The channel driver and the app: `odrive/ODriveChannel.*`
  (ADR-0014 with its 2026-12-08 amendments: position and velocity control
  by streaming `Set_Input_Pos` + `vel_ff` in `POSITION_CONTROL`, gains
  through `SET_GAINS`, STOP `disable` / faults → IDLE, watchdog → the
  configured stop_mode (IDLE with `stop_mode: disable`), `DRIVER` fault on
  an axis error, 500 ms without heartbeat or a drive restart, motor-side
  units), `boards/esp32/can/TwaiCanBus.*` and
  `Mcp2515CanBus.*`, `firmware/src/esp32_odrive/` (the owner's bench: one
  channel, node ID 2; the CAN back end, pins and bit rate in
  `board_config.h`, marked `OWNER BENCH` with the values the owner gave), a
  `--odrive N` option for `native_device` (N channels on a `SimCanBus` with
  `SimODrive`s), `profiles/esp32_odrive_can.example.yaml` (gear_ratio 100,
  node_id 2), `docs/boards/esp32-can-odrive.md` (after the Phase 4 close
  PR creates it: the driver's status, wiring for both back ends, the 5 V
  MISO divider for MCP2515 modules, the odrivetool settings).

- [x] **P5-T12** The simple Arduino API ([ADR-0015](adr/0015-simple-arduino-api.md)):
  `RoboSim.h` and `easy/` (the global `robot`, `addJoint`, `begin`,
  `beginWiFi`, `update`, `joint(i)` / `joint("name")` read access; drivers
  `ODrive`, `StepDir`, `PwmHBridge`; encoder `Quadrature`; `CanBus::twai` /
  `CanBus::mcp2515`; fixed pools from `config.h`), `library.properties` and
  `examples/` (`01_ODriveCAN` for the owner's bench, `02_StepDir`,
  `03_WiFi`), `firmware/src/esp32_easy_example/` (builds `01_ODriveCAN`),
  native tests that build the same sketch against `SimCanBus` +
  `SimODrive`, and `docs/ARDUINO_API.md` (the API, and a "coming from
  DCLabRobot" table: gear ratio and limits live in the robot file).

### Acceptance
- Native: `ODriveChannel` against `SimODrive`: enable → `CLOSED_LOOP` with
  velocity 0 first; a position command reaches the target within 1 % of the
  move; STOP `disable` → IDLE within one control tick; the watchdog → the
  configured stop_mode (IDLE with `stop_mode: disable`) and `WATCHDOG`
  latched within `watchdog_ms` + 10 %; a heartbeat with an
  axis error → `DRIVER` latched; 500 ms without heartbeat while enabled →
  `DRIVER`; `SET_GAINS` → exactly one `Set_Pos_Gain` and one
  `Set_Vel_Gains` frame with the right floats; every frame's id is
  `(2 << 5) | cmd` for node 2.
- The conformance suite (both levels) passes against `native_device
  --odrive 2` over pty and TCP.
- `pio run -e esp32_odrive` builds with 0 library warnings for both back ends
  (TWAI default, `-D ROBOSIM_CAN_MCP2515`) and prints RAM and flash.
- CAN load at 100 Hz telemetry + the setpoint stream (100 Hz at rest,
  200 Hz while moving; amended 2026-12-08), 2 axes moving, 250 kbit/s:
  computed from the frame log, ≤ 40 % of the bus.
- Simple API: the `01_ODriveCAN` sketch is ≤ 8 lines of code; natively it
  answers `HELLO`, lists one `odrive_can` channel and passes the conformance
  suite at both levels; `esp32_easy_example` builds with 0 library warnings;
  no heap allocation after `setup()` (a native test counts `new`/`malloc`).

### Module notes
- **Owner:** firmware library (`odrive/`, `sim/` new files, `boards/esp32/can/`),
  `firmware/src/esp32_odrive/`, `native_device`. **In:** protocol v0 via
  `Device`; **out:** CAN frames. **Depends on:** `ICanBus` (P5-T1),
  `SET_GAINS` (P5-T9), `autowp-mcp2515`. **Protocol:** `DRIVER` fault code.
  **HAL:** a `Channel` that delegates its loop (documented in
  HARDWARE_ABSTRACTION §6 by this task).

## Results

Closed 2026-12-08 as 🟡 **done in simulation, hardware test pending**. CI on
`main` (backend 3.11/3.13, frontend, Playwright, native firmware tests, the
board builds, `native_device` + conformance) is green after the last merge.

| Task | PR | Notes |
|---|---|---|
| P5-T1 contracts | #72 | |
| P5-T2 step metrics, filters | #74 | |
| P5-T3 system identification | #77 | FOPDT and DC motor, numpy only |
| P5-T4 FakeDevice PID plant, `SET_GAINS` | #78 | P5-H1 (#90): overspeed latches `LIMIT` like the firmware |
| P5-T5 recorder and CSV | #75 | |
| P5-T6 tuning API | #92 | |
| P5-T7 telemetry dock | #84 | |
| P5-T8 tuning panel | #91 | P5-H2 (#97): gains forgotten on reconnect, confirm tied to the checked channel; P5-H4 (#98): review follow-ups |
| P5-T9 firmware `SET_GAINS`, v0 bandwidth | #80 | v0 measured at 73 % → binary v1 in Phase 6 (ADR-0020) |
| P5-T10 CANSimple, `SimCanBus`, `SimODrive` | #79 | |
| P5-T11 `ODriveChannel`, TWAI + MCP2515, `esp32_odrive`, `native_device --odrive` | #94 | Three review rounds; ADR-0014 amended (below) |
| P5-T12 simple Arduino API | #95 | `ODrive(...).currentLimit()` required |
| P5-H3 conformance watchdog timing | #96 | |
| P5-H5 conformance waits for rest before `SET_ZERO` | #99 | |

**Decisions taken during the phase** (by the owner's delegation; the owner may
overrule any of them; ADR-0014 lists them under *Amendments 2026-12-08*):
- The tuning e2e uses a 10× `ki` for the overshoot case (above).
- `ODriveChannel` streams **positions** with a velocity feed-forward (not
  velocities), so a lost link leaves the drive holding; it sends `Set_Limits`
  at enable; the ODrive's own watchdog (0.2 s) and
  `startup_closed_loop_control = False` are **required** settings (HT-10/11).
- The watchdog applies the channel's configured `stop_mode` (decel holds; IDLE
  with `stop_mode: disable`).
- ENABLE is refused while the ODrive is silent, has an axis error, or the
  current limit (`kCurrentLimitA` / `.currentLimit()`) isn't set by the owner.
- A restarted ODrive latches `DRIVER` and clears `homed` and the zero.
- The tuning panel forgets the gains it applied on reconnect and on each
  *Enable motors* (the profile's gains are sent again at enable).

**Review note:** at the owner's request ("skip the review, we need to go
fast"), #94's last fix commit (the MCP2515 abort by `TXREQ` bit-modify,
47daaf4) and #95 merged on green CI without a final review. Bench tests HT-10…
HT-12 cover that path on real hardware.

**For the owner:**
- Placeholders to fill in `firmware/src/esp32_odrive/board_config.h` before
  flashing: E-stop pin, `kCurrentLimitA`, `kGainsMatchDrive`, starting gains,
  following-error limit; in the profile: the USB id, `direction`,
  `zero_offset`. See [the board page](boards/esp32-can-odrive.md).
- **Open question (SAFETY.md rule 8):** the backend doesn't refuse *Enable
  motors* while a joint isn't homed (found in the P5-T11 review). Should it?
  That is a safety-rule change, so it waits for the owner.

**Follow-ups** (not in Phase 5): the conformance `at_rest` timeout message can
name a stale drift when the earlier cause was velocity (cosmetic); a CAN bus
at 250 kbit/s carries two moving ODrive axes at 39.4 % (a third needs its own
bus or 500 kbit/s); `test_analysis_sysid`'s 50 ms timing test fails on a
heavily loaded machine (passes alone and in CI).

## Hardware tests (owner only)

Agents never flash a board or move a real motor. The coordinator copies
these rows into [HARDWARE_TESTS.md](HARDWARE_TESTS.md) (its file) at phase
close. The owner's bench: laptop USB-C →
FireBeetle 2 ESP32-E → MCP2515 (CS 5, SPI 18/19/23, 250 kbit/s, 8 MHz) or
TJA1050/MCP2562 on TWAI → MKS ODrive Mini (fw 0.5.x, node 2, 1:100).

| ID | Test | Needs |
|---|---|---|
| HT-10 | `esp32_odrive` flashed; the ODrive's own current, velocity and trajectory limits set with odrivetool no looser than the robot file; `robotic-simulator conformance --serial PORT` at level `protocol` passes; the ODrive's heartbeat seen | the bench, MCP2515 back end |
| HT-11 | The same at level `motion`, motor **off the gearbox output** or the joint free to turn, E-stop in reach; STOP and unplugging USB put the axis in IDLE within `watchdog_ms` | HT-10 |
| HT-12 | HT-10 with the TWAI back end and a TJA1050/MCP2562 transceiver | the transceiver |
| HT-13 | In the app: enable, jog ±5°, step test with the default ODrive gains, then a `pos_gain` change while enabled; record and download the CSV | HT-11 |
| HT-14 | System identification on the HT-13 recording: compare the fitted τ with the ODrive's configured bandwidth; note the numbers | HT-13 |
| HT-15 | The `01_ODriveCAN` example from the Arduino IDE (library installed from `firmware/lib/RoboSimDevice`): HT-10 passes with it | HT-10 |

The owner records each result as `HW_OK HT-n <board>` or
`HW_FAIL HT-n <board> <notes>`.

## Follow-ups (not in Phase 5)

- Per-joint hardware setup in the UI, D-H parameters, the kinematic diagram
  and the robot editor: Phase 6, in parallel.
- Binary protocol v1: in Phase 6 (Step 7, ADR-0020), as P5-T9's measurement required.
- Fold `gains_checks.py` into the conformance tool (`conformance/`).
- Automatic log files on disk; frequency-response (chirp) identification.
- ODrive firmware 0.6 (a different CAN protocol).

## Risks

| Risk | Mitigation |
|---|---|
| Bad gains make a real joint oscillate | Unchanged device protections (following error, limits, watchdog, STOP); the PID panel shows the last good gains and a one-click restore; HT-13 is done with E-stop in reach |
| The step test's ramp input confuses users ("that's not a step") | ADR-0013: the result chart draws the real input; the text explains it; raising `hw.speed` sharpens it |
| 500 Hz telemetry floods the WebSocket | ADR-0012: ≤ 100 Hz to the browser; full rate only in the recorder |
| The analysis numbers are subtly wrong | Closed-form references with numeric tolerances (Step 2), and the step metrics computed two ways (live and from the CSV) |
| The simulated ODrive differs from the real one | Frames checked against the ODrive 0.5 documentation and DCLabRobot's working code; HT-10–HT-14 on the real bench |
| MCP2515 modules at 5 V damage the ESP32's MISO | The wiring page says so (a 1 kΩ / 2 kΩ divider), as DCLabRobot's README does |
| An `autowp-mcp2515` update breaks the build | Pinned to a version in `platformio.ini` |
| uPlot in jsdom (no canvas) | Unit tests cover the data and the buffers; charts are tested in Playwright |

---

## Task board

Claim a task with `mkdir /home/den/Documents/RS-status/claims/<ID>` once
every task it depends on is MERGED. Edit only the files your task owns, plus
its tests. Docs listed with a task belong to that task. Any other doc change
goes under "Requests" in the PR, and the coordinator applies it when the phase
closes. A file can move to a later task once the earlier owner's PR is merged
(written "after T1").

| ID | Task | Files it owns | Depends on | Branch |
|---|---|---|---|---|
| P5-T1 | Contracts and stubs (both phases) | `api/schemas.py`, `api/app.py`, `api/recordings.py`, `api/editor/__init__.py` (Phase 6's after this), `analysis/{__init__,types}.py`, `telemetry/__init__.py`, `hardware/protocol/{messages,json0}.py`, `backend/tests/contract/ws_examples.json`, `backend/tests/test_protocol_json0.py`, `backend/pyproject.toml`, `frontend/src/api/messages.ts`, `frontend/package.json`, `frontend/package-lock.json`, `frontend/index.html`, `frontend/src/main.ts`, `frontend/src/ui/graphs/index.ts`, `frontend/src/ui/tuning/index.ts`, `firmware/platformio.ini`, `firmware/lib/RoboSimDevice/src/can/ICanBus.h`, `frontend/tests/unit/wsContract.p5.test.ts`, `firmware/src/esp32_odrive/main.cpp`, `firmware/src/esp32_easy_example/main.cpp` (placeholders), `docs/WEBSOCKET_API.md`, `docs/DEVICE_PROTOCOL.md` | P4-T8 (#59), P4-H3 (they edit the same contract files) | feat/p5-t1-contracts |
| P5-T2 | Step metrics, tracking error, filters | `analysis/{step,tracking,filters}.py`, `backend/tests/test_analysis_step.py`, `backend/tests/test_analysis_filters.py` | T1 | feat/p5-t2-analysis |
| P5-T3 | System identification | `analysis/sysid.py`, `backend/tests/test_analysis_sysid.py` | T1 | feat/p5-t3-sysid |
| P5-T4 | FakeDevice PID plant + `SET_GAINS` | `hardware/devices/fake.py`, `hardware/devices/sim_plant.py`, `backend/tests/test_fake_device.py`, `backend/tests/test_fake_plant.py`, `backend/tests/gains_checks.py`, `backend/tests/test_fake_gains.py` | T1 | feat/p5-t4-fake-plant |
| P5-T5 | Recorder and CSV | `telemetry/{recorder,csv}.py`, `api/recordings.py` (after T1), `backend/tests/test_recorder.py`, `backend/tests/test_recordings_api.py` | T1 | feat/p5-t5-recorder |
| P5-T6 | Tuning API in the session | `session/hardware.py`, `hardware/manager.py`, `hardware/devices/client.py`, `backend/tests/test_ws_tuning.py` | T1, T2, T4, T5 | feat/p5-t6-tuning-api |
| P5-T7 | Telemetry dock (uPlot) | `frontend/src/ui/graphs/*` (after T1), `frontend/tests/unit/graphs*.test.ts`, `frontend/tests/e2e/telemetry-graphs.spec.ts`, `docs/UI_DESIGN.md` (after P4-T9); also touched `frontend/index.html`, `frontend/src/main.ts` and the new `frontend/src/ui/viewMode.ts` (the Basic / Advanced switch, #84) | T1 | feat/p5-t7-graphs |
| P5-T8 | Tuning panel | `frontend/src/ui/tuning/*` (after T1), `frontend/tests/unit/tuning*.test.ts`, `frontend/tests/e2e/tuning.spec.ts`, `docs/GETTING_STARTED.md` (after P4-T9) | T1, T6 (for its e2e) | feat/p5-t8-tuning-ui |
| P5-T9 | Firmware `SET_GAINS` + v0 bandwidth | `firmware/lib/RoboSimDevice/src/{protocol,device,channel}/*`, `firmware/test/{test_protocol,test_device,test_channel}/*`, `firmware/test/vectors/*`, `tools/make_protocol_vectors.py` (`SET_GAINS` out of `FIRMWARE_LATER`), `tools/measure_bandwidth.py`, `backend/tests/test_bandwidth.py`, `docs/DEVICE_PROTOCOL.md` §8 (after T1) | T1 | feat/p5-t9-fw-gains |
| P5-T10 | CANSimple codec + simulated ODrive | `firmware/lib/RoboSimDevice/src/odrive/CanSimple.*`, `firmware/lib/RoboSimDevice/src/sim/{SimCanBus,SimODrive}.*`, `firmware/test/test_odrive_sim/*` | T1 | feat/p5-t10-sim-odrive |
| P5-T11 | ODrive channel, CAN back ends, ESP32 app | `firmware/lib/RoboSimDevice/src/odrive/ODriveChannel.*`, `firmware/lib/RoboSimDevice/src/boards/esp32/can/*`, `firmware/src/esp32_odrive/*` (after T1), `firmware/src/native_device/*`, `firmware/test/test_odrive_channel/*`, `backend/tests/test_firmware_odrive.py`, `backend/tests/test_firmware_gains.py`, `profiles/esp32_odrive_can.example.yaml`, `docs/boards/esp32-can-odrive.md` (after the Phase 4 close PR), `docs/HARDWARE_ABSTRACTION.md` | T1, T4, T9, T10, P4-T10 (conformance levels) | feat/p5-t11-odrive-channel |
| P5-T12 | Simple Arduino API | `firmware/lib/RoboSimDevice/src/RoboSim.h`, `firmware/lib/RoboSimDevice/src/easy/*`, `firmware/lib/RoboSimDevice/library.properties`, `firmware/lib/RoboSimDevice/library.json`, `firmware/lib/RoboSimDevice/examples/*`, `firmware/src/esp32_easy_example/*` (after T1), `firmware/test/test_easy/*`, `docs/ARDUINO_API.md` | T1, T10, T11 | feat/p5-t12-arduino-api |

Paths under `api/`, `analysis/`, `telemetry/`, `session/` and `hardware/`
are in `backend/src/robotic_simulator/`. The coordinator owns this plan,
`docs/ROADMAP.md`, `docs/ARCHITECTURE.md` (module rows, at phase close),
`docs/README.md`, `README.md`, `CLAUDE.md`, `docs/HARDWARE_TESTS.md` and the
ADRs.

**Waves:** (P4-T8, P4-H3) → T1 → T2, T3, T4, T5, T7, T9, T10 at once → T6,
T8, T11 → T12.

**Phase 4 files still open:** P4-T8/P4-H3 (contract files, `fake.py`,
`session/hardware.py`: hence T1 waits for them), P4-T9 (`frontend/src/ui/*`,
`app/*`, `styles.css`, `frontend/tests/unit/*`, UI_DESIGN, GETTING_STARTED:
Phase 5 only adds **new** files there, and edits those two docs after P4-T9),
P4-T10 (`conformance/`, `device_conformance.py`, `cli.py`,
`playwright.config.ts`, the hardware e2e specs: Phase 5 doesn't touch them),
P4-H2 (`connectWizard.ts`, e2e specs: not touched).

### Shared files with Phase 6

P5-T1 owns every file both phases need: `messages.ts` (it adds Phase 6's
types too), `schemas.py`, `ws_examples.json`, `wsContract.test.ts`,
`WEBSOCKET_API.md`, `api/app.py` (it includes Phase 6's empty
`api/editor/` router), `package.json` and its lock, `pyproject.toml`,
`index.html`, `main.ts` and `platformio.ini`. Phase 6 owns
`ROBOT_DESCRIPTION.md`, `model/*`, `robots/*`, `docs/schema/robot-*`,
`frontend/src/viewer/*`, `frontend/src/robots/*`, `frontend/src/api/rest.ts`,
`frontend/vite.config.ts`, `frontend/editor.html`, `frontend/src/editor/*`,
`api/editor/*` (after P5-T1) and `hardware/profiles/*`. Nobody edits
`styles.css` (each new UI brings its own CSS file); `ARCHITECTURE.md` is the
coordinator's.

**Merging:** the owner's fast rules of 2026-12-08
(`RS-status/autopilot-4windows-prompt.md`): green CI, mergeable, one
`LGTM (wN)` or `LGTM (wN-sub)` from someone who didn't write it.
