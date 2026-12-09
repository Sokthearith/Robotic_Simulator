# 🧩 Phase 7: Parity with the owner's v7.4 prototype

> **Status: 🟡 closed in simulation (2026-12-09); all areas A–G done, bench tests open.** Rewritten short on 2026-12-08 at the owner's
> request: "you don't have to follow everything, you can do better… do not
> overcomplicate it." The UI built here is plain and working; the owner
> plans a **new UI after Phase 7**.

**Reference:** `legacy/v7.4/version 7.4/` (code) and `legacy/README2.md`
(release notes; ignore its Windows paths). Read it for ideas and test
values; never edit `legacy/`.

**Rules that still hold:** kinematics, planning and analysis in Python
(ADR-0001); control loops on the device (ADR-0006); settings saved to the
hardware profile, not board flash (ADR-0027); SAFETY.md, including the
owner's Phase 7 decisions below. No new dependency. Every CLAUDE.md check
passes before a commit to `main`.

## Owner decisions (2026-12-08)

- **Calibration moves and auto-tuning on real motors:** allowed only after
  the user confirms the bench and E-stop (`hw.bench.confirm`); each move
  ≤ 15° at ≤ 25 % speed; tuning stops on overshoot; a gain over 10× its
  start asks first. → SAFETY.md **rule 11**.
- **Programs:** simulator only (`program.run` on hardware → `SIM_ONLY`).
- **RC servos:** allowed; before every *Enable motors* a dialog names each
  servo and the park angle it jumps to; servos count as homed. → SAFETY.md
  **rule 12**.
- **Power-on pose zeroing:** not adopted (ADR-0028).

## What we build (the simplest version of each)

| Area | What | Main files |
|---|---|---|
| **A. Motion** | Trapezoid and quintic joint moves; straight-line (Cartesian) moves; programs of waypoints (joint/linear, speed %, dwell) played in the simulator, loop, collision-checked before playing; last move's analysis + CSV; tool jog in world/tool frame; workspace point cloud | `motion/`, `session/{motion,jog}.py`, `kinematics/reach.py`, `api/{motion,workspace}.py`, `joints/simulated.py` |
| **B. Model 0.2** | Wall/ceiling `mount`; `mimic` joints (grippers); `capsule` collision shape; `part`/`tool`/`builder:` fields accepted; URDF import of `<mimic>` and STL/OBJ meshes (converted to GLB) | `model/`, `kinematics/{fk,jacobian,ik_dls,workspace}.py`, `collision/` |
| **C. Simulation 2.0 UI** | Program panel, charts of the last move + CSV, jog pad, workspace cloud, ortho/perspective + view presets + PNG export, drag the IK target, collision list | `frontend/src/ui/sim/`, `frontend/src/viewer/` |
| **D. Robot builder** | Editor start view: v7.4's templates, add/insert/delete/reorder joints and modules, end effectors (grippers with mimic fingers), base and mount, undo/redo, stat bars (reach, DOF) from the backend, simple procedural parts with capsules, *Try in the simulator*; 4 new robots | `model/builder/`, `api/editor/{builder,drafts,stats}.py`, `frontend/src/editor/builder/` |
| **E. Hardware setup v2** | Driver catalog (ODrive/MKS, A4988, DRV8825, TMC2209, TB6612FNG, DRV8871, MD10C, L298N, BTS7960, SG90, MG996R, generic servo; SimpleFOC planned), architectures (CAN driver, MCU driver, direct servo, encoder only) × motor kinds with reasons for impossible pairs; supply and logic-level checks; live wiring diagram (SVG); collapsible panels; sketch for each supported driver | `hardware/catalog/`, `hardware/{catalog,wiring,sketch}.py`, `api/editor/{hardware,wiring}.py`, `frontend/src/editor/hardware/` |
| **F. Protocol + firmware** | Additive protocol: `encoder2`/`pid_source`/`pos2`, motor types `rc_servo` and `none` (`NACK NO_MOTOR`), `GET_GAINS`, `TEST_MOVE` (bounded on the device); FakeDevice with gearbox error, backlash, servo, encoder-only and a *miswired* scenario; firmware: second encoder, servo, encoder-only, `TEST_MOVE`, `GET_GAINS`, AS5047/AS5600, dual-PWM H-bridge; simple-API names | `hardware/protocol/`, `hardware/devices/`, `conformance/`, `firmware/lib/RoboSimDevice/` |
| **G. Lab + calibration** | Hardware session: servo enable confirm, encoder-only joints, gains read/save to profile; motor lab: 2–60 s window, encoder compare (backlash, drift, gear check), step IAE + hints + last-5 overlay, test patterns (bench rules), auto telemetry rate; calibration wizard: bench confirm → wiring → direction → gear ratio → travel limits → auto-tune → save, "✓ calibrated" | `session/{hardware,patterns,calibration,tuning}.py`, `analysis/`, `telemetry/bandwidth.py`, `frontend/src/ui/{graphs,tuning,calibrate}/` |

**Order:** A, B, C, E, F run at once (the contracts from P7-T1 are already
on `main`). D starts when B is in (it needs mount, mimic, capsule), and G
when F is in (it needs the new FakeDevice).

**Skipped on purpose** (cosmetic, or replaced by the new UI): paint
finishes and colour schemes, outline edges, environment lighting,
turntable, drag-a-part-to-move-its-joint, DAE meshes, a CI job compiling
every generated sketch. Programs on hardware and board-flash settings stay
out (owner).

## Done when

- **A:** joint moves respect velocity and acceleration limits and all
  joints arrive together; a linear move keeps the tool on the line (≤ 0.1 mm);
  a program plays in the simulator, a colliding one is refused before it
  starts, and on hardware it is refused with `SIM_ONLY`.
- **B:** every robot in `robots/` and every v4 golden value is unchanged; a
  mount gives FK = mount × floor FK; a URDF gripper with `<mimic>` imports;
  STL and OBJ meshes import and draw.
- **C, D:** one Playwright spec each walks the main flow (C: build, save,
  load and play a program, see the charts, jog, show the cloud; D: template
  → edit → undo/redo → save → *Try in the simulator*).
- **E:** every (architecture, motor kind) pair is either allowed or greyed
  out with a reason (table test); bad supply voltage and a 5 V-logic driver
  without a level shifter are errors; the wiring diagram never powers a
  motor from the MCU; the owner's bench sketch is unchanged.
- **F:** the conformance suite passes on FakeDevice and `native_device` in
  v0 and `bin1`; an old (Phase 6) device still works; `TEST_MOVE` never
  exceeds its bounds; every firmware env builds; the Mega fits.
- **G:** on the miswired FakeDevice the wizard finds and fixes each mistake,
  measures the gear ratio and saves to the profile; no calibration command
  goes beyond 15° or 25 % speed, none before the bench confirmation; the
  encoder compare finds a 0.69° backlash; SAFETY.md rules 11 and 12 written.

## Bench tests (owner only, at phase close → HARDWARE_TESTS.md)

HT-30 dual-PWM DC drivers · HT-31 AS5047/AS5600 · HT-32 ODrive joint with a
second (joint) encoder · HT-33 following error on the joint encoder · HT-34
RC servo enable dialog and no pulses while disabled · HT-35 encoder-only
joint · HT-36 calibration wizard on the bench · HT-37 auto-tune with the
E-stop in hand · HT-38 lab patterns and STOP · HT-39 a generated sketch per
driver on the owner's ESP32 boards.

## Results (2026-12-09)

Closed at the owner's word ("you can close it for now… do it later") with
areas A–F done in simulation; **area G (motor lab + calibration wizard) is
a follow-up**. Tests were cut to each area's own checks (owner: "cut the
tests, just make it faster"); the full suite ran once at close.

| Area | Result |
|---|---|
| A. Motion | ✅ joint and linear moves, programs (simulator only, `SIM_ONLY` on hardware), tool jog, workspace, CSV |
| B. Model 0.2 | ✅ mounts, mimic joints, capsules, STL/OBJ → GLB; 0.1 files and every v4 golden unchanged |
| C. Simulation 2.0 UI | ✅ program panel, charts, jog, cloud, views, PNG, drag target (`sim2.spec.ts`) |
| D. Robot builder | ✅ templates, build list, undo/redo, stats, *Try in the simulator*; 4 new robots |
| E. Hardware setup v2 | ✅ driver catalog, pair/supply/logic checks, wiring SVG, sketches per driver; bench sketch unchanged |
| F. Protocol + firmware | ✅ `encoder2`/`pos2`, `rc_servo`, `none`, `GET_GAINS`, `TEST_MOVE` (bounded on the device), AS5047/AS5600, dual-PWM; FakeDevice gearbox/backlash/miswired; 252 native tests; Mega 75.0 % RAM. 🟡 not flashed |
| G. Lab + calibration | ✅ (resumed 2026-12-09) servo enable dialog (rule 12), encoder-only joints, gains read/save to the profile; motor lab: patterns, encoder compare (0.69° backlash found), step IAE + hints + last 5, auto telemetry rate, 2–60 s window; calibration wizard bench → wiring → direction → gear/protractor → zero → limits → auto-tune → save, ≤ 15° and ≤ 25 % speed (rule 11). 🟡 not on hardware |

**Area G** was resumed and done the same day (`calibration.spec.ts`; backend
`test_p7_calibration.py`, `test_p7_lab.py`). Its known gaps: no request picks
the profile in use (a save makes one; the first `hw.calib.save` needs a name);
the gear step needs `encoder2` (else the protractor); `pos2` isn't in the CSV
export; a TCP device's profile can't be saved yet; "✓ calibrated" marks last
while the page is open (no API reads them back). Known gaps from F: the firmware's line-size check assumes
≤ 5 telemetry fields; the joint encoder's cpr isn't taken from the profile;
`native_easy` answers `TEST_MOVE` with `NOT_SUPPORTED`; an ODrive refuses
`pid_source: joint`.

Bench tests for the owner: HT-30…HT-39 ([HARDWARE_TESTS.md](HARDWARE_TESTS.md)).
