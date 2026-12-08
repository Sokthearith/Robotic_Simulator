# ADR-0012: Telemetry recording and analysis live in the backend

- **Status:** Accepted by delegation (owner, 2026-12-08); the owner may overrule
- **Date:** 2026-12-08
- **Deciders:** window 1 (coordinator), by the owner's delegation for Phases 5–6

## Context
Phase 5 adds live graphs, step response metrics (overshoot, settling time),
tracking error, filters (low-pass, Kalman), data logging with CSV export and
system identification. Questions:
1. Where is high-rate telemetry kept, and where does the math run?
2. How much of it goes to the browser?
3. What does a recording look like on disk?
4. Which numeric libraries?

Constraints: kinematics and math stay in Python
([ADR-0001](0001-kinematics-in-python-backend.md)); no feedback loop in the
backend or browser ([ADR-0006](0006-real-time-control-on-microcontroller.md));
a device may stream up to `max_telemetry_hz` (500 Hz on FakeDevice and the
firmware), while `hw.telemetry` goes to every watching tab over one WebSocket.

## Options considered
1. **Record and analyse in the browser** from `hw.telemetry`.
   - Pro: no new backend code for recordings.
   - Con: every frame at full rate goes over the WebSocket to every tab;
     analysis in TypeScript splits the math between two languages and can't
     be tested with the Python suite; a closed tab loses the log.
2. **Record and analyse in the backend; the browser gets a decimated stream
   and results.** A per-device ring buffer keeps every frame at the device
   rate; `hw.telemetry` to the browser is capped at 100 Hz (the newest frame
   wins); recordings are taken from the buffer and analysed by pure Python
   functions; CSV is downloaded over HTTP.
   - Pro: one place for the math, tested with numbers in pytest; the
     WebSocket load doesn't grow with the device rate; recordings survive a
     page reload.
   - Con: a new backend package and REST endpoint; results reach the browser
     after a round trip (fine: analyses aren't live).
3. **Record on the device** (a buffer dumped after a test).
   - Pro: exact control-rate samples.
   - Con: a protocol change, RAM the small boards don't have (Mega: 8 KB),
     and each port would need it.

## Decision
Option 2.
- **Ring buffer:** `telemetry/recorder.py` keeps the last 60 s of each
  device's frames (device clock `t`, every streamed field, per channel).
- **Browser stream:** `hw.telemetry` stays one frame per message, at most
  **100 Hz** per device. `hw.telemetry_rate {device, hz}` sets the device rate
  (≤ `max_telemetry_hz`, else `NOT_SUPPORTED`).
- **Recordings:** `hw.record.start` / `hw.record.stop` (and `hw.step`) make a
  recording: an id, the joints and channels, the fields, and the frames,
  kept in memory (the last 20, at most 60 s each). The target is
  `pos + err` when `err` is streamed.
- **CSV:** `GET /api/recordings/{id}.csv` (the browser learns the ids from
  `hw.recording` replies; there is no list endpoint): a `#` header block (device, fw,
  robot, mapping, gains, rate, start time), then one row per frame:
  `t,joint,channel,pos,vel,cur,err,out,target` in SI units (s, rad or m),
  empty cells for fields the device doesn't stream. UTF-8, `.` decimals.
- **Math:** `analysis/` holds pure functions on numpy arrays: step metrics,
  tracking error, filters, system identification. **numpy only**, no scipy:
  linear least squares and closed-form filters cover Phase 5, and it keeps
  the install small.
- **System identification models:** (a) first order plus dead time on
  velocity, `K/(τs+1)·e^(−θs)`; (b) the DC-motor position model
  `K/(s(τs+1))`. Both fit by linear least squares on a discretised ARX
  form; the result has its parameters and the fit's R².

## Consequences
- Graphs show ≤ 100 Hz live; full-rate data is in recordings and analysis
  results (decimated to ≤ 2,000 points per series for plotting).
- Logging = recordings + CSV. Writing logs to disk automatically is not in
  Phase 5.
- Adding scipy later needs its own decision.
- Follow-up: P5-T1 (contracts), P5-T2/T3 (math), P5-T5 (recorder, CSV),
  P5-T6 (session API).

## Revisit if
Users need live full-rate graphs (then batch frames per message), or the
binary protocol v1 raises rates far above 500 Hz.
