# 🧩 Phase 7: Parity with the owner's v7.4 prototype, the detailed plan

> **Status: 🟡 in progress** (the owner said go on 2026-12-08).
> **Scope (owner, 2026-12-08):** copy **everything** v7.4 does, improved
> where our architecture allows. The owner plans a **new UI after Phase 7**,
> so the UI built here is functional, accessible and consistent with the
> current style, without extra visual polish. The hardware parts end in the owner's bench
> tests [HT-30…HT-39](#hardware-tests-owner-only). All work happens directly
> on `main` in the main checkout, each builder in its own files; the
> coordinator commits after the tests pass ([Task board](#task-board)).

> **Why this phase exists:** the owner's prototype went on to v7.4
> (`legacy/v7.4/version 7.4/`, release notes in `legacy/README2.md`;
> reference only, never edited). It has things our app lacks: a **robot
> builder** (templates, parts, end effectors, mounts, paint, CAD-style
> parts, stat bars), **Simulation 2.0** (linear moves, programs, tool jog,
> workspace cloud, charts, view controls, collision with depth), a
> **hardware setup v2** (driver catalog with architectures, power checks,
> a live wiring diagram), **firmware** for more hardware (two encoders per
> joint, RC servos, encoder-only joints, AS5047/AS5600, dual-PWM DC
> drivers), a **motor lab** (encoder compare, step-test history, test
> patterns) and a **calibration wizard**. Phase 7 brings each of these
> into our architecture: kinematics and analysis in Python
> ([ADR-0001](adr/0001-kinematics-in-python-backend.md)), real-time loops
> on the device ([ADR-0006](adr/0006-real-time-control-on-microcontroller.md)),
> the catalog in the backend ([ADR-0019](adr/0019-editor-files-and-hardware-setup.md)),
> settings in the hardware profile on the computer
> ([ADR-0027](adr/0027-settings-saved-to-the-profile.md)), and
> [SAFETY.md](SAFETY.md)'s rules, with two rule changes the owner approved.
> v7.4's JavaScript math is ported to Python, never copied into the browser.
> The v7.4 product name is not adopted.
>
> **Done when:**
> 1. **Motion** (simulator): a trapezoid or quintic joint move never exceeds
>    a joint's velocity or acceleration limit (1e-9) and every joint arrives
>    within one 10 ms sample of the others; a **linear move** keeps the TCP
>    within 0.1 mm of the straight line at every sample (20 random reachable
>    segments of `articulated` and `dh_6dof`); a 6-waypoint **program**
>    (joint and linear segments, speed %, dwell, both profiles) plays in the
>    simulator in its planned time ± one sample; a colliding program is
>    refused before it plays, with the first collision time; `program.run`
>    in hardware mode is refused with `SIM_ONLY`.
> 2. **Model:** a URDF with a `<mimic>` gripper imports and its FK equals a
>    reference FK written in the test (1e-9, 1,000 poses); a wall and a
>    ceiling mount give FK = mount transform × floor FK (1e-9); every robot
>    in `robots/` still round-trips through URDF (1e-9) and every 0.1 golden
>    value is unchanged; an STL (binary and ASCII) and an OBJ fixture import,
>    convert to GLB and render Z-up (Playwright); a DAE file gets a warning
>    naming it.
> 3. **Simulation 2.0 UI** (Playwright, axe 0 violations): build a program
>    from poses, save it as JSON, reload the page, load it, play it, and see
>    the charts of the last move (joint positions and speeds, tool speed,
>    path length, peak speed) and download their CSV; jog the tool 10 mm
>    along world X and along tool X (TCP moves 10 ± 0.1 mm in that frame);
>    show a 3,000-point workspace cloud (backend < 1 s); switch ortho/persp
>    and Iso/Front/Right/Top, turn outline edges on, export a non-empty PNG;
>    drag the IK target in 3D and the robot follows (IK reply < 100 ms); the
>    collision HUD names each touching pair with its depth.
> 4. **Robot builder** (Playwright, axe 0): from a template, insert a part,
>    add a module, pick a gripper end effector, a wall mount, a link style
>    and a paint scheme, undo and redo 20 steps, see the stat bars update
>    with ▲/▼ within 150 ms, drag a joint in 3D, save, press *Try in the
>    simulator*, and move the robot there by IK. The TCP at home of each of
>    v7.4's 8 templates equals v7.4's (its `tests/platform.test.mjs` values,
>    1e-6 m). An editor-made robot folded into itself is flagged as
>    colliding (its parts carry capsules).
> 5. **Hardware setup v2:** every v7.4 driver model is in the backend catalog
>    with its source and a `verified` flag; every impossible (architecture,
>    motor type) pair is greyed out with a reason (a table test over all
>    pairs); a supply voltage out of the driver's range, and a 5 V-logic
>    driver (BTS7960) without a level shifter, are errors; for every driver
>    model the wiring diagram's motor power comes from a supply, never from
>    the MCU (test), and an unmapped required pin is drawn dashed red
>    (Playwright); the generated sketch for every supported driver, encoder
>    and channel type builds in CI for `esp32dev`, and the owner's bench
>    sketch still equals its golden file; panels collapse, *Open all* and
>    *Close all* work and the state is remembered.
> 6. **Firmware and protocol:** the conformance suite (with a new
>    `dual_encoder` check group) passes on FakeDevice and `native_device`
>    in v0 and `bin1`; a channel with `encoder2` streams `pos2` and its PID
>    follows the encoder `pid_source` names; an encoder-only channel answers
>    `ENABLE` with `NACK NO_MOTOR`; an RC servo channel sends no pulses while
>    disabled; `GET_GAINS` returns what `SET_GAINS` set; `TEST_MOVE` never
>    exceeds `test_move_max`, duty 0.3 or 2 s (native tests); every env
>    builds with 0 library warnings and the Mega stays ≤ 75 % RAM.
> 7. **Motor lab:** the graph window goes from 2 to 60 s and keeps 60 s at
>    100 Hz; on FakeDevice with a 5.2 : 5 belt and 0.69° backlash the encoder
>    compare finds the backlash within 0.05° and suggests the ratio within
>    0.5 %; the step test reports IAE (equal to a numeric reference, 1e-6),
>    tuning hints and an overlay of the last 5 runs with their gains; a sine
>    pattern on FakeDevice stops within one control tick of STOP; the
>    automatic telemetry rate keeps the link at ≤ 50 %.
> 8. **Calibration:** on the miswired FakeDevice (reversed stepper, 5.2 vs 5
>    belt, reversed joint encoder, reversed DC motor encoder) the wizard
>    finds each mistake, fixes it, measures the gear ratio, marks the travel
>    ends, tunes, and saves everything to the profile; the joint shows
>    "✓ calibrated" in the hardware shell and the editor; no command sent
>    during calibration or tuning goes beyond 15° or 25 % speed, and none is
>    sent before the bench confirmation (tests assert every command);
>    automatic tuning stops on overshoot and never sets a gain above 10× its
>    start without a confirmation.

| Step | What | Status |
|---|---|---|
| 1 | Contracts and decisions (ADR-0021…0030, written with this plan) | 📋 P7-T1 |
| 2 | Motion and model backend | 📋 P7-T2…T7 |
| 3 | Simulation 2.0 in the main app | 📋 P7-T8…T11 |
| 4 | Robot builder in the editor | 📋 P7-T12…T14 |
| 5 | Hardware setup v2 | 📋 P7-T15…T18 |
| 6 | Firmware and protocol | 📋 P7-T19…T22; bench tests HT-30…HT-35 |
| 7 | Motor lab | 📋 P7-T23, T24; HT-32, HT-38 |
| 8 | Calibration wizard | 📋 P7-T25, T26; HT-36, HT-37 |

**Decisions** (the coordinator's, by the owner's delegation of 2026-12-08,
unless marked *owner*; the owner may overrule any delegated one):

| # | Question | Decision |
|---|---|---|
| 1 | Mesh formats; collision for meshes and builder parts | [ADR-0021](adr/0021-mesh-formats-and-collision-capsules.md) (amends ADR-0018): **GLB stays native**; STL and OBJ accepted on URDF import and **converted to GLB by the backend** (pure Python, no new dependency); DAE not supported, a warning names it; meshes stay visual only; collision from a new **`capsule`** shape, fitted to the builder's procedural parts and written once at import for a mesh link without `<collision>` |
| 2 | Mimic joints | [ADR-0022](adr/0022-mimic-joints.md): `mimic: {joint, multiplier, offset}`, not in the joint vector, in FK/Jacobian/IK/collision; from and to URDF; never a hardware channel |
| 3 | Where the robot builder lives | [ADR-0023](adr/0023-robot-builder-in-the-editor.md) (amends ADR-0016): the **builder is the editor's start view**; changes reach the main app when saved, plus **Try in the simulator** (saves a `.draft`, opens it). ADR-0016's size trigger is met: stay **framework-free, split into modules** (≤ ~800 lines each). Parts are generated in Python and written into the robot file (`part` shapes, `capsule` collisions, `tool`, a `builder:` block) |
| 4 | Wall and ceiling mounts | [ADR-0024](adr/0024-robot-mounts.md): `mount: {type: floor \| wall \| ceiling, height}`, one base transform; **`robot-description/0.2`** (0.1 files load unchanged) |
| 5 | Two encoders per joint | [ADR-0025](adr/0025-dual-encoders-per-joint.md): `CONFIGURE_JOINT` `encoder2`, `pid_source`; telemetry `pos2`; `features: dual_encoder`; additive in v0 and `bin1` |
| 6 | RC servo and encoder-only channels | [ADR-0026](adr/0026-rc-servo-and-encoder-only-channels.md): motor types `rc_servo` and `none`; `none` refuses `ENABLE`. **Owner:** servos allowed with a warning dialog before every enable; servos count as homed |
| 7 | Where tuned and calibrated settings are saved | [ADR-0027](adr/0027-settings-saved-to-the-profile.md): **owner:** the **hardware profile on the computer**, no board flash. Delegated: `GET_GAINS` read-back; calibrated limits as a narrow-only profile override; `hardware-profile/0.2` |
| 8 | Power-on pose zeroing (v7.4) | [ADR-0028](adr/0028-no-power-on-pose-zeroing.md): **not adopted** (SAFETY.md rule 8) |
| 9 | Calibration moves and automatic tuning on real motors | [ADR-0029](adr/0029-calibration-moves-and-automatic-tuning.md): **owner:** allowed with limits (bench confirmation and E-stop in reach; ≤ 15°, ≤ 25 % speed; tuning stops on overshoot, > 10× asks). New device message `TEST_MOVE`, bounded on the device. Lab test patterns under the same rules |
| 10 | Programs on real hardware | [ADR-0030](adr/0030-motion-programs-in-the-backend.md): **owner:** **simulator only**; on hardware, one target at a time. Planning in a new backend package `motion/` |

### Owner decisions (answered 2026-12-08)

The four questions this plan raised were answered by the owner on
2026-12-08. They are decisions, not open questions; no task waits on them.

| | Question | Owner's answer | Where it lands |
|---|---|---|---|
| (a) | Calibration open-loop moves and automatic tuning on real motors (SAFETY.md rules 1, 2, 6, 9) | **Allowed with limits.** Only after the user confirms the motors are on the bench and the E-stop is in reach. Moves ≤ 15° at ≤ 25 % speed. Tuning stops on overshoot and never sets gains above 10× without asking | ADR-0029; **SAFETY.md rule 11** (a rule change approved by the owner), written by P7-T25 |
| (b) | Programs (multi-move sequences) on real hardware | **Simulator only.** On hardware, moves stay one target at a time | ADR-0030; P7-T3 refuses `program.run` in hardware mode |
| (c) | RC servo enable (no feedback: the first command jumps) | **Allowed with a warning.** Before *Enable motors* a dialog names each servo joint that will jump and the angle it jumps to (its saved park angle); the user confirms every time. Servos count as homed | ADR-0026; **SAFETY.md rule 12** and a note in rule 8 (a rule change approved by the owner), written by P7-T20 |
| (d) | Storing settings in board flash | **Profile on the computer only**, no board flash | ADR-0027; P7-T20, P7-T25 |

**SAFETY.md text to add** (the owning tasks copy it, adjusting only the
✅ status lines):

> **11. Bench motions** (owner decision, 2026-12-08; ADR-0029). Calibration
> moves (including the open-loop direction test, `TEST_MOVE`), automatic
> tuning and lab test patterns run only after the user confirms, in the
> app, that the motors are on the bench and the E-stop is in reach
> (`hw.bench.confirm`; asked again after a reconnect, a fault or a new
> robot). Each move is at most 15° (or 15 mm) from where it starts, at most
> 25 % of the joint's velocity limit. `TEST_MOVE` is bounded on the device
> (travel ≤ `test_move_max`, duty ≤ 0.3, ≤ 2 s) and stopped by `STOP`,
> `ESTOP` and the watchdog. Automatic tuning stops on overshoot, never sets
> a gain above 10× its starting value without asking (`CONFIRM_NEEDED`),
> and restores the starting gains on a fault or STOP.
>
> **12. RC servos** (owner decision, 2026-12-08; ADR-0026). A servo has no
> feedback and jumps to its first command. Before every *Enable motors*
> the app names each servo joint and the park angle it will jump to, and
> the backend refuses `hw.enable` without that confirmation. No pulses are
> sent while disabled; servo power never comes from the MCU.
>
> *Rule 8, added sentence:* RC servos count as homed: their position is the
> commanded one (rule 12).

### Open decision (the coordinator's reading; a default, nothing waits)

- **Lab test patterns on real motors** (ROADMAP open decision #28). The
  owner's answer (b) is about programs; patterns are one-joint lab motions,
  so ADR-0029 puts them under the bench-motion rules of (a). If the owner
  reads (b) as covering patterns too, P7-T23 refuses `hw.pattern.start` on
  a real device: a one-line change. **Recommendation:** keep the default.

Kinematics, planning, sampling, collision and every analysis stay in Python;
the browser draws, edits drafts, and sends requests. The device protocol
changes in additive ways only: `encoder2`, `pid_source` and
`test_move_max` in `CONFIGURE_JOINT`; `pos2` in `TELEMETRY` (v0 field and a
`bin1` layout); motor types `rc_servo` and `none`; `GET_GAINS` / `GAINS`;
`TEST_MOVE` / `TEST_MOVE_DONE`; `features` `dual_encoder`, `get_gains`,
`test_move`; `NACK NO_MOTOR`. A v0 device from Phase 6 keeps working.

```mermaid
flowchart LR
    subgraph Editor [editor.html]
        BLD["Builder (start view)<br/>templates · parts · tool · mount · paint · stats"]
        TBL["D-H table · diagram"]
        HW["Hardware v2<br/>arch · driver · power · wiring SVG"]
    end
    subgraph App [index.html]
        SIM["Simulation 2.0<br/>program · jog · charts · cloud · views"]
        LAB["Motor lab"]
        CAL["Calibration wizard"]
    end
    subgraph Backend [Python backend]
        MOT["motion/<br/>profiles · plans · programs · analysis"]
        MOD["model/<br/>0.2: mount · mimic · capsule · part<br/>builder/ · mesh_convert"]
        COL["collision/<br/>capsules · depth"]
        HWB["hardware/<br/>catalog v2 · wiring · sketch · protocol"]
        ANA["analysis/<br/>step · encoders · autotune · calibration"]
    end
    BLD <-->|REST| MOD
    SIM <-->|WS| MOT
    HW <-->|REST| HWB
    LAB <-->|WS| ANA
    CAL <-->|WS| ANA
    HWB <-->|"v0 / bin1"| DEV["Device<br/>dual encoders · servo · TEST_MOVE"]
```

**Layout** (new):

```
backend/src/robotic_simulator/
  motion/            profiles.py · plan.py · program.py · analysis.py
  model/             mesh_convert.py · glb.py · builder/ (catalog, parts, templates, v74_import)
  kinematics/reach.py
  hardware/          catalog/driver_models.yaml · wiring.py
  analysis/          hints.py · encoders.py · autotune.py · calibration.py
  session/           motion.py · jog.py · patterns.py · calibration.py
  telemetry/bandwidth.py
  api/               workspace.py · motion.py · editor/{builder,drafts,stats,wiring}.py
frontend/src/
  ui/sim/            program/ · charts/ · jog.ts · workspace.ts · collisionHud.ts · viewToolbar.ts
  ui/calibrate/      the wizard · ui/collapsible.ts · ui/servoConfirm.ts
  viewer/            camera.ts · edges.ts · drag.ts · png.ts · cloud.ts · cad/
  editor/builder/    shell · list · history · panels/ · stats.ts
  editor/hardware/wiring.ts
firmware/lib/RoboSimDevice/src/
  boards/esp32/      HobbyServoMotor · As5047Encoder · As5600Encoder · Esp32HBridgeMotor
robots/              cylindrical.yaml · polar.yaml · desktop_3axis.yaml · pan_tilt.yaml
docs/                ADDING_HARDWARE.md · CALIBRATION.md · schema/{robot-description-0.2,hardware-profile-0.2,program-0.1}.json
```

---

## Step 1: Contracts

### Tasks
- [ ] **P7-T1** Phase 7's shared files, done (and committed) first:
  - **WebSocket** (`api/schemas.py`, `frontend/src/api/messages.ts`,
    `backend/tests/contract/ws_examples.p7.json`, `docs/WEBSOCKET_API.md`
    new §§ marked 📋): `motion.plan` → `motion.planned {duration, analysis}`;
    `program.check`, `program.run {program, loop, playback}`,
    `program.stop`, `program.progress {t, segment}`, `program.done
    {analysis}`; `ik.jog {frame: world|tool, dxyz, drpy}`; `hw.bench.confirm`;
    `hw.pattern.start {joint, kind, amplitude, period, cycles}`,
    `hw.pattern.stop`; `hw.calib.*` (`wiring`, `direction`, `gear`,
    `protractor`, `mark_end`, `autotune`, `save`) with progress and result
    messages; `hw.gains.read`, `hw.gains.save`; `hw.telemetry_auto`;
    `analysis.encoders`; `hw.enable` gains `confirm_servos`; `hw.telemetry`
    and recordings gain `pos2`; `hw.step_result` gains `iae`, `hints`;
    errors `SIM_ONLY`, `BENCH_NOT_CONFIRMED`.
  - **REST** (`frontend/src/api/rest.ts`, stub routers answering 501):
    `GET /api/robots/{name}/workspace?n=` (`api/workspace.py`),
    `GET /api/motion/last.csv` (`api/motion.py`), `POST
    /api/editor/builder/parts`, `GET /api/editor/builder/catalog`, `POST
    /api/editor/builder/import-v74` (`api/editor/builder.py`), `PUT
    /api/editor/drafts/{name}` (`api/editor/drafts.py`), `POST
    /api/editor/stats` (`api/editor/stats.py`), `POST
    /api/editor/hardware/wiring` (`api/editor/wiring.py`).
  - **Routing stubs** (answer `NOT_IMPLEMENTED`): `motion.*`, `program.*`
    → `session/motion.py`; `ik.jog` → `session/jog.py`; `hw.pattern.*` →
    `session/patterns.py`; `hw.calib.*`, `hw.bench.confirm` →
    `session/calibration.py`; `hw.telemetry_auto` →
    `telemetry/bandwidth.py`; the dispatch lines in `api/ws.py`,
    `session/robot_session.py` and `session/hardware.py`.
  - **Device protocol** (`docs/DEVICE_PROTOCOL.md`, marked 📋): the
    additions listed above the diagram, with the `bin1` type ids and the
    `TELEMETRY` layout with `pos2`.
  - **Robot description** (`docs/ROBOT_DESCRIPTION.md`,
    `docs/schema/robot-description-0.2.json`): `mount`, `mimic`, `capsule`
    and `part` shapes, end-effector `tool`, the `builder:` block (§§ marked
    📋). **Profile** (`hardware/profiles/schema.py`, loading 0.1 and 0.2,
    `docs/schema/hardware-profile-0.2.json`): per channel `driver_model`,
    `supply_v`, `level_shifter`, `motor_feedback`, `encoder2`, `pid_source`,
    `servo {min_us, max_us, range, park}`, `calibrated {date, steps}`; per
    joint `limits` (narrow-only). **Program** `docs/schema/program-0.1.json`.
  - **Frontend mount points:** `frontend/index.html` (Program, Jog and
    Charts tabs, the view toolbar, a *Calibrate* button),
    `frontend/src/ui/sim/index.ts` (no-op mounts), `frontend/src/editor/main.ts`
    (the Builder start view), `frontend/src/editor/builder/index.ts` (no-op),
    `frontend/src/robots/types.ts` (mount, mimic, capsule, part, tool in the
    parsed model), hooks in `frontend/src/ui/hardwareShell.ts` (servo
    confirm, calibrate, "✓ calibrated" marks).

### Acceptance
- Every CLAUDE.md check passes; the main app and the editor look and behave
  as before (every Phase 1.5–6 e2e spec passes); each new message has an
  example in `ws_examples.p7.json` that both `schemas.py` and
  `messages.ts` accept; every stub answers `NOT_IMPLEMENTED` or 501 in plain words.
- A 0.1 robot file and a 0.1 profile load exactly as before; the model
  code refuses 0.2-only fields with a plain message until P7-T5 is done.

### Module notes
- **Owner:** one window. **Protocol/HAL:** documented only (📋), no code
  path changes. No new dependency in Phase 7 (STL/OBJ parsing and the GLB
  writer are pure Python; three's `TransformControls` and
  `RoomEnvironment` ship with `three`).

## Step 2: Motion and model backend

### Tasks
- [ ] **P7-T2** `motion/`: `profiles.py` (trapezoid, quintic; duration
  from velocity and acceleration limits), `plan.py` (synchronised joint
  move; linear move: IK every 5 mm or 2° seeded with the previous solution,
  orientation slerp, fails with the reason and the distance done), `analysis.py`
  (joint positions and speeds, tool speed, path length, peak speed, CSV
  rows). Ports v7.4's `platform/sim/trajectory.js` and `workspace.js
  analyseMotion` (ideas and test values only).
- [ ] **P7-T3** Programs and playback in the simulator: `motion/program.py`
  (waypoints: joint or linear, speed %, dwell, profile; one timeline;
  loop; `program-0.1` load and save, robot and joint names checked),
  `session/motion.py` (`motion.*`, `program.*`; `SIM_ONLY` in hardware
  mode), `joints/simulated.py` (plays a plan at 60 Hz; a single
  `joints.command` uses a trapezoid now), `session/robot_session.py`
  (collision check along every simulator plan with `collision.path`,
  first collision time), `api/motion.py` (last move's CSV).
- [ ] **P7-T4** Tool jog and workspace: `session/jog.py` (`ik.jog`: target =
  current TCP ⊕ step in the world or tool frame; solved with the session's
  IK; simulator: a short move; hardware: one target, ≤ 5 mm / 5°, the
  existing checks), `kinematics/reach.py` (N poses within limits, fixed
  seed: points, reach, horizontal reach, z range), `api/workspace.py`.
- [ ] **P7-T5** Robot file 0.2 ([ADR-0022](adr/0022-mimic-joints.md),
  [ADR-0024](adr/0024-robot-mounts.md)): `model/{schema,robot,loader}.py`
  (`mount`, `mimic` with its checks, `capsule`, `part` and `tool` shapes
  validated, `builder:` kept as data), `kinematics/{fk,jacobian,ik_dls}.py`
  (mount transform; mimic values and the chain rule), `kinematics/workspace.py`
  (mount), `model/urdf_export.py` (`<mimic>`; the mount as a fixed joint
  from `world`).
- [ ] **P7-T6** URDF import v2 ([ADR-0021](adr/0021-mesh-formats-and-collision-capsules.md)):
  `model/urdf_import.py` (`<mimic>`; a `world` fixed joint → `mount`;
  STL/OBJ meshes converted; DAE → placeholder + warning naming it; a
  bounding capsule for a mesh link without `<collision>`, with a warning),
  `model/mesh_convert.py` (binary and ASCII STL, OBJ with groups → GLB;
  units and Y-up handled once), `model/glb.py` (the GLB writer moved from
  `tools/make_glb.py`, which keeps a thin wrapper), `api/editor/urdf.py`
  (a package folder upload with meshes; size caps).
- [ ] **P7-T7** Collision v2: `collision/shapes.py` (`capsule`),
  `collision/checker.py` (depth or clearance per pair; links joined by
  fixed joints checked as one body; `collision.ignore_home_contacts`: pairs
  touching at home are designed contact), `collision/path.py` (first
  collision with its depth). ROBOT_DESCRIPTION.md §8 text through
  "Requests" (P7-T1 owns it).

### Acceptance
- T2: Done-when 1's profile and linear-move numbers; v7.4's
  `tests/platform.test.mjs` trajectory cases give the same durations
  (1e-6 s); a linear move through a singularity fails with a reason, never
  NaN; planning a 2 m linear move takes < 50 ms.
- T3: Done-when 1's program items; a program saved for `scara` is refused
  by `articulated` with the joint names in the message; STOP during a
  program stops at the current sample.
- T4: world and tool jog of Done-when 3 (backend tests, 1e-4 m); 3,000
  points in < 1 s; the same seed gives the same points; a hardware jog
  outside limits is refused with `OUT_OF_LIMITS` before anything is sent.
- T5: Done-when 2's mimic and mount items; every v4 golden and every Phase
  1.5–6 robot test unchanged; a mimic of a mimic, a loop or a limit that
  doesn't hold over the leader's range is refused naming the joint.
- T6: Done-when 2's STL/OBJ/DAE items; a 5 MB+ mesh or a path outside the
  upload is refused; the three Phase 6 URDF fixtures import as before.
- T7: capsule ↔ every shape tested against sampled points; depth within
  1 mm of a brute-force reference; the v4 golden contacts unchanged; one
  check of the 6-DOF arm still < 3 ms.

### Module notes
- **Owners:** `motion` (T2, T3), `session` (T3, T4), `kinematics.reach`
  (T4), `model` + `kinematics` (T5), `model` URDF import (T6), `collision`
  (T7). **In:** robot files, programs, targets; **out:** plans, samples,
  analysis, models. **Depends on:** numpy only. **Protocol/HAL:** none.
  **Tests:** `test_motion_*.py`, `test_program.py`, `test_jog.py`,
  `test_reach.py`, `test_mount.py`, `test_mimic.py`,
  `test_urdf_import_v2.py`, `test_mesh_convert.py`, `test_collision_v2.py`.

## Step 3: Simulation 2.0 in the main app

### Tasks
- [ ] **P7-T8** Viewer controls: `viewer/camera.ts` (perspective and
  orthographic, Iso/Front/Right/Top, fit), `viewer/edges.ts` (outline edges
  toggle), `viewer/png.ts` (PNG export), `viewer/scene.ts` (three's
  `RoomEnvironment` lighting, on-demand rendering), `viewer/drag.ts`
  (reusable helpers: an IK-target gizmo on `TransformControls`, and
  "drag a part to move its joint" turning a screen delta into a joint delta;
  the browser never computes FK), `ui/sim/viewToolbar.ts`.
- [ ] **P7-T9** Procedural CAD parts: `viewer/cad/*` (geometry for each
  `part` kind of ADR-0023: housing with end caps and bolt circle, flange,
  plate, tube, T-slot beam, rail and carriage, telescopic, quill, pedestal,
  floor plate, riser, U-yoke, the 9 tool bodies; paint finishes metallic,
  matte, gloss), `viewer/parts.ts` and `viewer/buildRobot.ts` (`part` and
  `capsule` shapes), `frontend/src/collision/*` (the display copy knows `capsule`).
- [ ] **P7-T10** Program and charts panels: `ui/sim/program/*` (add the
  current pose, joint or linear segment, speed %, dwell, profile, reorder,
  play, stop, loop, playback speed, save and load JSON, a colliding
  program's first collision shown on its segment), `ui/sim/charts/*` (uPlot,
  reusing `ui/graphs/` helpers: joint positions, joint speeds, tool speed;
  path length and peak speed; CSV download from `/api/motion/last.csv`).
- [ ] **P7-T11** Direct manipulation and readouts: `ui/sim/jog.ts` (X/Y/Z,
  Rx/Ry/Rz, world or tool, 1–50 mm / 1–15°, hold to repeat in the
  simulator), `ui/sim/workspace.ts` + `viewer/cloud.ts` (the point cloud
  coloured by height, reach and z range), `ui/sim/collisionHud.ts` (pairs
  with depth; on/off), `app/controller.ts` (drag the IK target → `ik.solve`
  at ≤ 30 Hz; end-effector choice; Home button), `ui/panels.ts` (near-limit
  warning, TCP rpy and T₀ⁿ readout, rpy target for `full` robots).

### Acceptance
- T8: view presets and PNG in `views.spec.ts`; the v4 self-test and every
  Phase 1.5–6 e2e spec still pass; edges and env light off keep today's look.
- T9: each part kind renders in `parts.spec.ts` (screenshot per kind, light
  and dark); a robot without `part` shapes draws exactly as before; unit
  tests check each generator's bounding box against its parameters.
- T10, T11: Done-when 3 (`program.spec.ts`, `sim-tools.spec.ts`); axe 0;
  keyboard use for every new control; no new code computes kinematics
  (review checklist item).

### Module notes
- **Owners:** `frontend.viewer` (T8, T9), `frontend.ui.sim` (T10, T11),
  `frontend.app` (T11). **Depends on:** T1; T3 (T10's e2e), T4, T7 (T11),
  T5 (T9's served shapes). **Protocol/HAL:** none.

## Step 4: Robot builder in the editor

### Tasks
- [ ] **P7-T12** Builder backend ([ADR-0023](adr/0023-robot-builder-in-the-editor.md)):
  `model/builder/catalog.py` (templates: v7.4's 8, with `cylindrical`,
  `polar`, `desktop_3axis`, `pan_tilt` as new files in `robots/`; modules
  spherical wrist, 2-axis wrist, universal joint, linear lift, XY gantry as
  D-H row groups; 9 end effectors with TCP length, grippers with mimic
  fingers; bases pedestal, plate, riser, none; link styles plate, tube,
  T-slot beam; linear styles rail, telescopic, quill; paint schemes),
  `model/builder/parts.py` (draft → `part` visuals + fitted `capsule`
  collisions in link frames; design warnings: below the base plane, a
  carriage into the pedestal, no length after the last joint),
  `model/builder/v74_import.py` (v7.4 builder JSON, mm/deg → a 0.2 draft),
  `api/editor/builder.py`, `api/editor/drafts.py` (`.draft` files,
  reserved suffix), `api/editor/stats.py` (DOF, reach, horizontal reach,
  vertical range from `kinematics/reach.py`, 700 poses), `model/catalog.py`
  (drafts listed as such).
- [ ] **P7-T13** Builder shell: `editor/builder/{shell,list,catalogView,history,trySim}.ts`,
  `builder.css` (start view with template cards; build list Base → joints →
  end effector → paint; insert with **+** between slots; drag to reorder;
  duplicate; delete; part types revolute, continuous, prismatic, fixed and
  modules; 8 moving joints, 12 parts; undo/redo with Ctrl+Z / Ctrl+Y, 100
  steps; *Try in the simulator*), `editor/table/draft.ts` (insert at,
  duplicate, continuous and fixed), `editor/table/index.ts` (continuous and
  fixed in the type list), `docs/ROBOT_EDITOR.md` (the builder walk-through).
- [ ] **P7-T14** Builder panels: `editor/builder/panels/*` (joint type
  cards, d/a/α/θ sliders with 0/±90/180° snaps, range presets, lead for
  linear axes; end effector with tool length and a grip slider; base and
  mount with height; link and linear style; colours, finish, schemes),
  `editor/builder/stats.ts` (stat bars with ▲/▼ after each change),
  `editor/preview/*` (CAD parts in the preview, a *Move joints* drag mode
  using `viewer/drag.ts`, turntable, *Test part*).

### Acceptance
- T12: v7.4 template TCPs (Done-when 4, 1e-6 m); the 4 new robots pass the
  robot-file suite (load, home collision-free, IK round trip, demo paths);
  every generated part has a capsule and the folded pose collides; parts
  for an 8-joint draft in < 50 ms; a draft can't escape the user folder or
  overwrite a built-in robot; each v7.4 template's JSON imports.
- T13, T14: Done-when 4 (`builder.spec.ts`); the Phase 6 `editor.spec.ts`,
  `diagram.spec.ts` and `hardware-setup.spec.ts` still pass; no editor file
  over ~800 lines; the builder names no robot type (it renders the catalog).

### Module notes
- **Owners:** `model.builder`, `api.editor` (T12); `frontend.editor.builder`
  (T13, T14), `frontend.editor.preview` (T14). **Depends on:** T5 (0.2
  fields), T7 (capsules), T4 (reach) for T12; T12, T8, T9 for T13/T14.
  **Protocol/HAL:** none; the robot description gains ADR-0023's fields.

## Step 5: Hardware setup v2

### Tasks
- [ ] **P7-T15** Catalog v2 and checks: `hardware/catalog/driver_models.yaml`
  (v7.4's models: ODrive v3.x / MKS ODrive Mini, A4988, DRV8825, TMC2209,
  TB6612FNG, DRV8871, MD10C, L298N, BTS7960, SimpleFOC Mini (planned,
  `firmware: null` with the reason), SG90, MG996R, generic servo, plus
  generic entries for old profiles; each with architecture, motor kind,
  firmware path, logic `{min, max, input_high_min, pin}`, motor supply
  `{min, max, pin}`, signals with driver pin names, tie-offs, outputs,
  notes, `source`, `verified`; only datasheet numbers, `null` + a note
  otherwise), `encoders.yaml` (AS5047 SPI, AS5600 I2C, the second-encoder
  roles), `boards.yaml` (`resources`: LEDC timers, PCNT units),
  `hardware/catalog.py` (architectures CAN driver / MCU driver / direct
  servo / encoder only; motor kinds BLDC / stepper / brushed DC / RC servo;
  `blocked[arch][kind]` with the reason; checks: supply vs range, logic
  threshold without a level shifter, planned model blocks save and sketch,
  generic model → "pick your exact driver", resources, servo pulse range
  and travel, second encoder pins), `api/editor/hardware.py`,
  `docs/HARDWARE_SETUP.md`, `docs/ADDING_HARDWARE.md` (add a driver model,
  a motor kind, a firmware path, a board).
- [ ] **P7-T16** Wiring diagram: `hardware/wiring.py` (a pure model from the
  catalog and the profile: nodes MCU, transceiver, CAN bus with 120 Ω,
  driver, motor, supply, encoders; wires signal/PWM, CAN, feedback, logic,
  motor power, phase, ground, missing; tie-offs and notes),
  `api/editor/wiring.py`, `editor/hardware/wiring.ts` + `wiring.css` (a
  generic SVG renderer: layout, legend, dashed red for missing, light and
  dark, *Download SVG*, a text list for screen readers).
- [ ] **P7-T17** Hardware tab v2: `editor/hardware/{index,model}.ts`,
  `hardware.css` (architecture → motor kind → driver model as cards, greyed
  with the reason; the driver card with logic and supply limits, firmware
  badge and source link; a signal table, driver pin ↔ GPIO; supply voltage
  and level shifter inputs; second encoder and "PID follows"; servo pulse
  range and park angle; the wiring diagram mounted per joint),
  `ui/collapsible.ts` (collapsible panels with a one-line summary,
  remembered, *Open all* / *Close all*; used by the editor's hardware tab).
- [ ] **P7-T18** Sketch generator v2: `hardware/sketch.py` and
  `backend/tests/data/sketch/*` (every supported driver model, DC
  `in_in` and frequency, RC servo, encoder only, AS5047/AS5600, two encoders
  per joint, with the simple API names of P7-T22), `tools/build_sketches.py`
  (writes one sketch per supported combination for the CI build job; the
  job itself through "Requests").

### Acceptance
- T15: Done-when 5's catalog and check items (`test_hw_catalog_v2.py`, a
  table test over every (architecture, motor kind) pair); every Phase 6
  profile loads and gives the same `CONFIGURE_JOINT` (byte-equal); the
  owner's bench profile has no new error.
- T16: motor power never from the MCU for every model; an unmapped required
  pin → a `missing` wire; the SVG matches a golden per architecture
  (`wiring.spec.ts`, light and dark).
- T17: Done-when 5's UI items (`hardware-setup-v2.spec.ts`); axe 0; the UI
  code names no driver (it renders the catalog).
- T18: every generated sketch builds for `esp32dev` in CI with 0 warnings;
  `owner_bench.ino` unchanged; a planned model gives no sketch, with the reason.

### Module notes
- **Owners:** `hardware.catalog` (T15), `hardware.wiring` +
  `frontend.editor.hardware.wiring` (T16), `frontend.editor.hardware` +
  `frontend.ui.collapsible` (T17), `hardware.sketch` (T18). **Depends on:**
  T1; T15 for T16–T18; T22's API names for T18. **Protocol/HAL:** none (the
  catalog and the profile's informational fields are never sent).

## Step 6: Firmware and protocol

### Tasks
- [ ] **P7-T19** Host protocol and FakeDevice: `hardware/protocol/{messages,json0,bin1,capabilities}.py`
  (`encoder2`, `pid_source`, `test_move_max`, `pos2`, `rc_servo`, `none`,
  `GET_GAINS`/`GAINS`, `TEST_MOVE`/`TEST_MOVE_DONE`, `NO_MOTOR`),
  `tools/make_protocol_vectors.py` + `firmware/test/vectors/*`,
  `hardware/devices/client.py`, `hardware/devices/fake.py` +
  `sim_plant.py` (a gearbox with ratio error and backlash between motor and
  joint encoders; servo and encoder-only channels; `TEST_MOVE`; `GET_GAINS`;
  the **miswired** scenario: reversed stepper, 5.2 vs 5 belt, reversed joint
  encoder, reversed DC motor encoder, and a reversed motor/encoder pair that
  runs away into the following-error fault), `cli.py` (`--gear-error`,
  `--backlash`, `--miswired`, `--servo`, `--encoder-only`),
  `conformance/*` (a `dual_encoder` group; `NO_MOTOR`; `TEST_MOVE` bounds),
  `docs/CONFORMANCE.md`.
- [ ] **P7-T20** Hardware session: `session/hardware.py` (`hw.enable`: leaves
  encoder-only joints out with a note, requires `confirm_servos` naming each
  servo and its park angle, else `CONFIRM_NEEDED`; servos count as homed;
  `pid_source` and `encoder2` sent; `hw.gains.read`; `hw.gains.save`),
  `joints/hardware.py` (the joint encoder as the joint's position),
  `hardware/mapping.py` (a mimic joint refused in plain words; second
  encoder scale), `hardware/profiles/{loader,profile}.py` (writing 0.2:
  gains, servo park, narrow-only limits), `ui/hardwareShell.ts` +
  `ui/servoConfirm.ts` (the enable dialog), **`docs/SAFETY.md` rule 12 and
  the rule 8 sentence** (text above), `docs/HARDWARE_ABSTRACTION.md` §§4–5.
- [ ] **P7-T21** Firmware channel layer: `firmware/lib/RoboSimDevice/src/{channel,device,protocol,sim}/*`
  (`Channel` with an optional second `IEncoder` and the follow switch, the
  following error on the followed encoder; a null motor for encoder-only,
  `ENABLE` → `NACK NO_MOTOR`; a `PassThrough` controller for servos;
  `TEST_MOVE` bounded on the device and stopped by STOP, ESTOP and the
  watchdog; `GET_GAINS`; `pos2` in v0 and `bin1`), native tests against the
  shared vectors, `firmware/platformio.ini` (`ROBOSIM_DUAL_ENCODER`, off
  on the Mega), `backend/tests/test_firmware_p7.py` (conformance on `native_device`).
- [ ] **P7-T22** Firmware drivers: `firmware/lib/RoboSimDevice/src/boards/esp32/*`
  (`HobbyServoMotor` on LEDC 50 Hz, `As5047Encoder` SPI, `As5600Encoder`
  I2C, `Esp32HBridgeMotor` with `pwm_dir` and dual-PWM `in_in` modes for
  TB6612/DRV8871/BTS7960/L298N, a frequency setting, duty 0 through each
  direction change), `boards/arduino/PwmHBridgeMotor.*` (`in_in` where the
  board allows), `easy/*` (`Servo(pin, min_us, max_us, range)`,
  `PwmHBridge::inIn(a, b).frequency(hz)`, `As5047(cs)`, `As5600()`,
  `.jointEncoder(...)`, `.pidFollows(...)`), examples, `docs/ARDUINO_API.md`.

### Acceptance
- T19: Done-when 6's host side; every new vector round-trips in v0 and
  `bin1`; random and truncated frames never raise; a Phase 6 device (no new
  features) passes every old test; the miswired FakeDevice produces each
  mistake deterministically.
- T20: `hw.enable` without `confirm_servos` → `CONFIRM_NEEDED` with every
  servo and its park angle (`test_ws_servo.py`); with an encoder-only joint
  the others enable; saved gains reload with `use_profile`; a profile
  `limits` wider than the robot file is refused; SAFETY.md rule 12 present.
- T21: Done-when 6's firmware items; `native` tests pass; conformance on
  `native_device` in v0 and `bin1` (pty and TCP); all envs build; Mega ≤ 75 %.
- T22: AS5047/AS5600 frame decoding tested natively with recorded frames;
  `in_in` duty → pin levels table-tested; every ESP32 env builds with 0
  library warnings; examples build in CI.

### Module notes
- **Owners:** `hardware.protocol`, `hardware.devices`, `conformance`
  (T19); `session.hardware`, `joints.hardware`, `hardware.mapping`,
  `hardware.profiles` (T20); firmware `channel`/`device`/`protocol` (T21);
  firmware `boards/esp32`, `easy` (T22).
- **Protocol/HAL:** yes, all additive (ADR-0025, ADR-0026, ADR-0027,
  ADR-0029). HAL: a second `IEncoder` per channel, `HobbyServoMotor`,
  `PassThrough`, two absolute encoders, a dual-PWM H-bridge.
  **SAFETY.md:** rule 12 and the rule 8 sentence (T20).
- **Tests:** shared vectors, Python codec and client tests, FakeDevice
  scenarios, native firmware tests, conformance in both encodings;
  HT-30…HT-35 on real boards.

## Step 7: Motor lab

### Tasks
- [ ] **P7-T23** Lab backend: `analysis/step.py` + `types.py` (IAE),
  `analysis/hints.py` (tuning hints per controller kind, from the channel's
  gain names: PID vs drive), `session/tuning.py` (the last 5 step runs per
  joint with their gains), `analysis/encoders.py` (Δ = motor − joint,
  mean, RMS and max, backlash at reversals, drift, gear-ratio check with a
  suggested ratio, XY series; `analysis.encoders`), `session/patterns.py`
  (back-and-forth, sine, triangle on one joint, generated in the backend,
  checked up front for limits and path collision over one period; under
  ADR-0029's bench rules on a device; stops on STOP, a fault, disconnect or
  tab close; records while running), `telemetry/bandwidth.py` (the
  sustainable telemetry rate from baud, encoding and fields;
  `hw.telemetry_auto`; a warning when frames are dropped).
- [ ] **P7-T24** Lab UI: `ui/graphs/*` (window 2–60 s, a ring sized for
  60 s at the stream rate, `err` and `out` on one chart with a second y
  axis, live RMS/max of the window, an *Encoder compare* chart: both
  positions, Δ, and an XY plot), `ui/tuning/*` (IAE, hints, an overlay and
  history table of the last runs, jog and go-to buttons, pattern controls,
  telemetry rate (auto or set), *Save to profile* and *Copy as profile
  YAML* for gains, *Read from device*).

### Acceptance
- T23: Done-when 7's backend numbers (`test_encoders.py` ports v7.4's
  `tests/lab_analysis.test.mjs` cases; IAE against a numeric reference);
  a pattern whose path collides or leaves the limits is refused before it
  starts; a pattern on a device without `hw.bench.confirm` →
  `BENCH_NOT_CONFIRMED`; the automatic rate keeps ≤ 50 % for 1–8 channels in v0 and `bin1`.
- T24: Done-when 7's UI items (`motor-lab.spec.ts` against FakeDevice with
  `--gear-error` and `--backlash`); axe 0; the Phase 5 `telemetry-graphs`
  and `tuning` specs still pass.

### Module notes
- **Owners:** `analysis`, `session.tuning`, `session.patterns`,
  `telemetry.bandwidth` (T23); `frontend.ui.graphs`, `frontend.ui.tuning`
  (T24). **Depends on:** T1; T19 (FakeDevice gearbox) for the e2e; T20
  (`pos2` in telemetry, gains save) for T24's compare chart and *Save to
  profile*. **Protocol/HAL:** none beyond Step 6.

## Step 8: Calibration wizard

### Tasks
- [ ] **P7-T25** Calibration backend: `session/calibration.py`
  (`hw.bench.confirm`; per joint: wiring check from telemetry with motors
  off (a tick per encoder that sees a hand-turn; two encoders counting
  opposite ways); direction: `TEST_MOVE` for MCU-driven motors, a 5°
  closed-loop jog for ODrive joints, then the check by eye; fixes as
  mapping `direction` and second-encoder invert, or "regenerate the sketch"
  when an invert is compile-time; gear ratio measured (±15° back-and-forth
  at ≤ 25 %) or with a protractor; travel ends marked with motors off;
  automatic tuning; save), `analysis/calibration.py` (direction and
  reversal logic from encoder deltas, gear-ratio fit, limits with a margin),
  `analysis/autotune.py` (≤ 6 step runs, ×0.65…×1.6 on `kp` / `pos_gain`,
  `ki` on a steady-state error, stop on overshoot, keep the best, never
  > 10× without a confirmation, restore on a fault), **`docs/SAFETY.md`
  rule 11** (text above), `docs/CALIBRATION.md`.
- [ ] **P7-T26** Calibration wizard UI: `ui/calibrate/*` (the bench
  confirmation; joint list with progress; steps Wiring, Direction, Gear,
  Zero & limits, First tuning, Save; skip, back, next; built from
  capabilities; zero step: *Set zero here* for incremental encoders, a saved
  `zero_offset` for absolute ones (no power-on pose, ADR-0028)),
  `ui/calibrated.ts` ("✓ calibrated" marks in the hardware shell and the
  editor's hardware tab, from the profile's `calibrated` block).

### Acceptance
- T25: Done-when 8's backend items against the miswired FakeDevice
  (`test_calibration.py`, every command sent is ≤ 15° and ≤ 25 % and none
  before the bench confirmation); autotune on the FakeDevice plant ends
  with overshoot ≤ 10 % and a shorter settling time than it started with;
  a fault mid-tune restores the starting gains; SAFETY.md rule 11 present.
- T26: Done-when 8 (`calibration.spec.ts`); axe 0; STOP works from every
  step; leaving mid-way saves nothing.

### Module notes
- **Owners:** `session.calibration`, `analysis` (T25);
  `frontend.ui.calibrate` (T26). **Depends on:** T19 (`TEST_MOVE`,
  miswired FakeDevice), T20 (session, profile writer), T23 (step runs and
  encoder analysis) for T25; T25 for T26. **Protocol/HAL:** uses
  `TEST_MOVE` (Step 6). **SAFETY.md:** rule 11 (T25).

## Results

*(Filled in at phase close.)*

## Hardware tests (owner only)

To be copied into [HARDWARE_TESTS.md](HARDWARE_TESTS.md) at phase close.
Every test starts with SAFETY.md §3: motor off the mechanism, low current,
E-stop in reach.

| ID | Test | Needs |
|---|---|---|
| HT-30 | DC dual-PWM (`in_in`): a TB6612FNG and a BTS7960 (with a level shifter) on an ESP32; enable, jog ±5°, a step test, ten direction changes with no driver fault; the BTS7960 without the level shifter is refused by the setup | P7-T22 sketch |
| HT-31 | AS5047 (SPI) and AS5600 (I2C) on an ESP32: direction, noise at rest (note it), and after a power cycle the same angle with the saved `zero_offset` (the joint counts as homed) | P7-T22 |
| HT-32 | The owner's bench: an ODrive joint with an AS5600 joint encoder as `encoder2`; `pos2` follows the joint; the encoder compare shows the backlash and a ratio near 100; `pid_source: joint` is refused for the ODrive | HT-20, HT-31 |
| HT-33 | An MCU-driven stepper with a motor and a joint encoder, `pid_source: joint`: holding the joint by hand at low current gives the following-error fault on the joint encoder | HT-31 |
| HT-34 | An RC servo: the enable dialog names the joint and its park angle; no pulses while disabled (scope or the servo stays limp); after enable it goes to park, then moves under the 25 % cap; servo power from its own supply | P7-T20, P7-T22 |
| HT-35 | An encoder-only joint: *Enable motors* enables the others and says why this one stays off; turning it by hand moves the model | P7-T20 |
| HT-36 | Calibration wizard on the owner's bench: no move before the bench confirmation; the direction test and the gear ±15° back-and-forth stay ≤ 15° at ≤ 25 % (watch odrivetool and the recording); travel ends marked by hand; save; reconnect, the profile reloads, "✓ calibrated" shown | HT-20 |
| HT-37 | Automatic tuning on the bench, E-stop in hand: stops on overshoot; a gain step above 10× asks first; pulling the USB cable mid-tune stops the motor (watchdog) and the next connect has the starting gains | HT-36 |
| HT-38 | Lab patterns on the bench: a sine of 10° on one joint for 30 s; STOP ends it at once; closing the tab ends it within `watchdog_ms` | HT-13 |
| HT-39 | A generated sketch per supported driver model on ESP32, ESP32-S3 and ESP32-C3 (what the owner has): flashed, `robotic-simulator conformance` at level `protocol` passes | P7-T18 |

## Follow-ups (🔮 future, not in Phase 7)

- Programs on real hardware (streaming setpoints from the backend; a new
  ADR and a SAFETY.md review; owner decision (b) keeps them in the simulator).
- Settings in board flash (owner decision (d): profile only).
- BLDC from MCU pins (SimpleFOC: a FOC firmware path) and CAN steppers:
  catalog entries marked planned only.
- DAE meshes; mesh-based collision; xacro; the modified D-H convention.
- STEP assembly import and the ROS 2 bridge (cut 2026-12-08).
- A raw (unprofiled) step test (ADR-0013 stays).

## Risks

| Risk | Mitigation |
|---|---|
| 26 tasks touch shared files at once, in one working tree on `main` | P7-T1 owns every shared file and adds routing stubs to separate modules; the task board lists each file's one owner; builders never stage or revert others' files; the coordinator commits per task after the tests pass |
| Builder math drifts back into the browser (v7.4 does it in JS) | Parts, stats, plans, jog targets and reach come from the backend; a review checklist item; T13/T14 tests mock the REST replies |
| Mount or mimic changes a golden value | 0.1 files take the old code path; every v4 golden and Phase 1.5–6 robot test runs unchanged in T5 |
| Bench motions hurt someone or something | Owner rule 11: bench confirmation, ≤ 15°, ≤ 25 %, `TEST_MOVE` bounded on the device, watchdog, tests asserting every command; HT-36…HT-38 with the E-stop in hand |
| A servo jumps unexpectedly | Owner rule 12: a dialog before every enable naming the joints and park angles; no pulses while disabled; HT-34 |
| Mega RAM (4 bytes of headroom) | `ROBOSIM_DUAL_ENCODER` off on the Mega; servo and AS5xxx drivers are ESP32 files; T21's acceptance keeps ≤ 75 % |
| Driver data copied wrong from v7.4 | Only datasheet numbers with a `source`; `verified` flag; `null` + a note when undocumented; a consistency test |
| STL/OBJ files from the wild (huge, malformed, paths) | Size caps, parsers that only count and read numbers, no path outside the upload, fuzz tests in T6 |
| The editor grows past maintainability | ADR-0023's module budget; revisit trigger at ~10,000 lines of DOM code |
| SAFETY.md edited by two tasks | Distinct rules (T20: rule 12 and the rule 8 sentence; T25: rule 11); T25 runs after T20 (wave 3), so it adds its rule to T20's text |

---

## Task board

**Everyone works directly on `main` in the main checkout**
(`/home/den/Documents/Robotic_Simulator`; owner, 2026-12-08): no feature
branches, no pull requests. Claim with `mkdir
/home/den/Documents/RS-status/claims/<ID>` once every task it depends on is
**done** (committed by the coordinator). Edit only the files your task owns,
plus its tests; never stage, commit or revert anyone else's files. Any
other change (a shared file, a doc another task owns) goes under
"Requests" in your hand-off note to the coordinator.

| ID | Task | Files it owns | Depends on | Branch |
|---|---|---|---|---|
| P7-T1 | Stubs and contracts | `api/schemas.py`, `api/ws.py`, `session/robot_session.py` and `session/hardware.py` (dispatch lines only; then T3 and T20 own them), `session/{motion,jog,patterns,calibration}.py` and `telemetry/bandwidth.py` (stubs), `api/{workspace,motion}.py`, `api/editor/{builder,drafts,stats,wiring}.py` (stubs), `api/app.py`, `api/editor/__init__.py`, `hardware/profiles/schema.py`, `backend/tests/contract/ws_examples.p7.json`, `docs/WEBSOCKET_API.md`, `docs/DEVICE_PROTOCOL.md`, `docs/ROBOT_DESCRIPTION.md`, `docs/schema/{robot-description-0.2,hardware-profile-0.2,program-0.1}.json`, `frontend/src/api/{messages,rest}.ts`, `frontend/src/robots/types.ts`, `frontend/index.html`, `frontend/src/ui/sim/index.ts`, `frontend/src/editor/main.ts`, `frontend/src/editor/builder/index.ts`, `frontend/src/ui/hardwareShell.ts` (hooks; then T20) | this plan | — (main) |
| P7-T2 | Motion planning | `motion/{__init__,profiles,plan,analysis}.py`, `backend/tests/test_motion_*.py` | T1 | — (main) |
| P7-T3 | Programs, simulator playback | `motion/program.py`, `session/motion.py`, `session/robot_session.py`, `joints/simulated.py`, `api/motion.py`, `backend/tests/test_program.py`, `backend/tests/test_ws_program.py` | T1, T2 | — (main) |
| P7-T4 | Tool jog, workspace, reach | `session/jog.py`, `kinematics/reach.py`, `api/workspace.py`, `backend/tests/test_jog.py`, `backend/tests/test_reach.py` | T1 | — (main) |
| P7-T5 | Robot file 0.2: mount, mimic | `model/{schema,robot,loader,urdf_export}.py`, `kinematics/{fk,jacobian,ik_dls,workspace}.py`, `backend/tests/test_{mount,mimic,model_v02}.py` | T1 | — (main) |
| P7-T6 | URDF import v2, STL/OBJ → GLB | `model/{urdf_import,mesh_convert,glb}.py`, `tools/make_glb.py`, `api/editor/urdf.py`, `backend/tests/test_{urdf_import_v2,mesh_convert}.py`, `backend/tests/data/urdf/*`, `backend/tests/data/meshes/*` | T5 | — (main) |
| P7-T7 | Collision v2 | `collision/{shapes,checker,path}.py`, `backend/tests/test_collision_v2.py` | T1 | — (main) |
| P7-T8 | Viewer controls and drag helpers | `frontend/src/viewer/{scene,camera,edges,png,drag}.ts`, `frontend/src/ui/sim/viewToolbar.ts`, `frontend/tests/unit/{camera,drag}*.test.ts`, `frontend/tests/e2e/views.spec.ts` | T1 | — (main) |
| P7-T9 | Procedural CAD parts | `frontend/src/viewer/cad/*`, `frontend/src/viewer/{parts,buildRobot}.ts`, `frontend/src/collision/*`, `frontend/tests/unit/cad*.test.ts`, `frontend/tests/e2e/parts.spec.ts` | T1, T5 | — (main) |
| P7-T10 | Program and charts panels | `frontend/src/ui/sim/program/*`, `frontend/src/ui/sim/charts/*`, `frontend/tests/unit/program*.test.ts`, `frontend/tests/e2e/program.spec.ts` | T1, T3 | — (main) |
| P7-T11 | Jog, workspace cloud, drag target, HUD | `frontend/src/ui/sim/{jog,workspace,collisionHud}.ts`, `frontend/src/viewer/cloud.ts`, `frontend/src/app/controller.ts`, `frontend/src/ui/panels.ts`, `frontend/tests/e2e/sim-tools.spec.ts` | T1, T4, T7, T8 | — (main) |
| P7-T12 | Builder backend | `model/builder/*`, `model/catalog.py`, `api/editor/{builder,drafts,stats}.py`, `robots/{cylindrical,polar,desktop_3axis,pan_tilt}.yaml`, `backend/tests/test_builder*.py`, `backend/tests/data/v74/*` | T4, T5, T7 | — (main) |
| P7-T13 | Builder shell | `frontend/src/editor/builder/{shell,list,catalogView,history,trySim}.ts`, `frontend/src/editor/builder/builder.css`, `frontend/src/editor/table/{draft,index}.ts`, `frontend/tests/unit/builder*.test.ts`, `frontend/tests/e2e/builder.spec.ts`, `docs/ROBOT_EDITOR.md` | T12 | — (main) |
| P7-T14 | Builder panels, stats, drag joints | `frontend/src/editor/builder/panels/*`, `frontend/src/editor/builder/stats.ts`, `frontend/src/editor/preview/*`, `frontend/tests/unit/builderPanels*.test.ts`, `frontend/tests/e2e/builder-panels.spec.ts` | T8, T9, T12 | — (main) |
| P7-T15 | Hardware catalog v2 and checks | `hardware/catalog/*`, `hardware/catalog.py`, `api/editor/hardware.py`, `backend/tests/test_hw_catalog_v2.py`, `docs/HARDWARE_SETUP.md`, `docs/ADDING_HARDWARE.md` | T1 | — (main) |
| P7-T16 | Wiring diagram | `hardware/wiring.py`, `api/editor/wiring.py`, `frontend/src/editor/hardware/{wiring.ts,wiring.css}`, `backend/tests/test_wiring.py`, `frontend/tests/e2e/wiring.spec.ts` | T15 | — (main) |
| P7-T17 | Hardware tab v2, collapsible panels | `frontend/src/editor/hardware/{index,model}.ts`, `frontend/src/editor/hardware/hardware.css`, `frontend/src/ui/collapsible.ts`, `frontend/tests/unit/{hwsetup,collapsible}*.test.ts`, `frontend/tests/e2e/hardware-setup-v2.spec.ts` | T15 | — (main) |
| P7-T18 | Sketch generator v2 | `hardware/sketch.py`, `backend/tests/test_sketch*.py`, `backend/tests/data/sketch/*`, `tools/build_sketches.py` | T15, T22 | — (main) |
| P7-T19 | Host protocol and FakeDevice | `hardware/protocol/{messages,json0,bin1,capabilities}.py`, `hardware/devices/{client,fake,sim_plant}.py`, `conformance/*`, `cli.py`, `tools/make_protocol_vectors.py`, `firmware/test/vectors/*`, `docs/CONFORMANCE.md`, `backend/tests/test_{protocol_p7,fake_p7,conformance_p7}.py` | T1 | — (main) |
| P7-T20 | Hardware session: encoders, servos, gains | `session/hardware.py`, `joints/hardware.py`, `hardware/mapping.py`, `hardware/profiles/{loader,profile}.py`, `frontend/src/ui/{hardwareShell,servoConfirm}.ts`, `docs/SAFETY.md` (rule 12, rule 8 sentence), `docs/HARDWARE_ABSTRACTION.md`, `backend/tests/test_ws_{servo,encoder2,gains_save}.py`, `frontend/tests/e2e/servo-enable.spec.ts` | T19 | — (main) |
| P7-T21 | Firmware channel layer | `firmware/lib/RoboSimDevice/src/{channel,device,protocol,sim}/*`, `firmware/test/test_p7_*/*`, `firmware/platformio.ini`, `backend/tests/test_firmware_p7.py` | T1 (vectors: T19) | — (main) |
| P7-T22 | Firmware drivers | `firmware/lib/RoboSimDevice/src/boards/esp32/*`, `firmware/lib/RoboSimDevice/src/boards/arduino/PwmHBridgeMotor.*`, `firmware/lib/RoboSimDevice/src/easy/*`, `firmware/lib/RoboSimDevice/examples/*`, `firmware/test/test_drivers_p7/*`, `docs/ARDUINO_API.md` | T1 | — (main) |
| P7-T23 | Motor lab backend | `analysis/{step,types,hints,encoders}.py`, `session/tuning.py`, `session/patterns.py`, `telemetry/bandwidth.py`, `backend/tests/test_{step_iae,hints,encoders,patterns,bandwidth_auto}.py` | T1 | — (main) |
| P7-T24 | Motor lab UI | `frontend/src/ui/graphs/*`, `frontend/src/ui/tuning/*`, `frontend/tests/unit/{graphs,tuning}*.test.ts`, `frontend/tests/e2e/motor-lab.spec.ts` | T23, T20 (compare chart, save) | — (main) |
| P7-T25 | Calibration backend | `session/calibration.py`, `analysis/{calibration,autotune}.py`, `docs/SAFETY.md` (rule 11), `docs/CALIBRATION.md`, `backend/tests/test_{calibration,autotune}.py` | T19, T20, T23 | — (main) |
| P7-T26 | Calibration wizard UI | `frontend/src/ui/calibrate/*`, `frontend/src/ui/calibrated.ts`, `frontend/tests/unit/calibrate*.test.ts`, `frontend/tests/e2e/calibration.spec.ts` | T25 | — (main) |

Paths under `api/`, `model/`, `kinematics/`, `collision/`, `motion/`,
`session/`, `joints/`, `analysis/`, `telemetry/`, `conformance/` and
`hardware/` are in `backend/src/robotic_simulator/`. The coordinator owns
this plan, `docs/ROADMAP.md`, `docs/ARCHITECTURE.md`, `docs/README.md`,
`README.md`, `CLAUDE.md`, `docs/HARDWARE_TESTS.md`, `docs/GLOSSARY.md`,
CI workflows and the ADRs. Status marks (📋 → ✅) in documents P7-T1 owns
are flipped by the coordinator at phase close, from each task's "Requests".

**Waves:**
- **Wave 0:** T1.
- **Wave 1** (after T1, all in parallel): T2, T4, T5, T7, T8, T15, T19,
  T21, T22, T23.
- **Wave 2:** T3 (T2), T6 (T5), T9 (T5), T11 (T4, T7, T8), T12 (T4, T5,
  T7), T16, T17 (T15), T18 (T15, T22), T20 (T19).
- **Wave 3:** T10 (T3), T13 (T12), T14 (T8, T9, T12), T24 (T23, T20),
  T25 (T19, T20, T23).
- **Wave 4:** T26 (T25).

**No new dependency.** Nobody edits `styles.css`, `package.json` or
`pyproject.toml` (a change goes through "Requests"). `legacy/` is never
edited: v7.4 is copied for ideas and test values only.

**Committing:** builders don't commit. When a task is finished, its
builder runs every CLAUDE.md check (and the task's e2e specs) and hands off
the list of files it changed; the **coordinator commits** them on `main`
once the tests pass, one commit per task (`P7-Tn: …`). Tasks that edit
`docs/SAFETY.md` (T20, T25) or add device messages (T19, T21) get a read by
someone who didn't write them before the coordinator commits. Because
everyone shares one working tree, a builder runs the full test suite before
handing off: a failure in a file it doesn't own goes back to that file's
owner, not into a fix.
