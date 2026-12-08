# 🛠️ Phase 6: Robot editor, URDF and meshes, the detailed plan

> **Status: 🟡 done in simulation, bench tests pending** (closed 2026-12-08).
> Every task is merged; see [Results](#results). Nothing was flashed: the
> owner's bench tests [HT-20…HT-22](HARDWARE_TESTS.md) wait for the owner.

> **Why this phase exists:** so far a robot is a YAML file written by hand,
> drawn with primitive shapes, and its hardware is set up in the connect
> wizard only. Phase 6 lets a user **build a robot in the browser** from
> D-H parameters (as in the owner's v6 prototype), see it in 3D and as a
> **kinematic diagram**, give its links **GLB meshes**, **import and export
> URDF**, and set up **each joint's hardware** (board, link, CAN back end,
> pins, CAN ID, encoder, gear ratio) from capabilities and a catalog. It adds
> more robots. It runs **at the same time as Phase 5**
> ([PLAN-phase-5.md](PLAN-phase-5.md)); the two share no file (below).
> **STEP import and the ROS 2 bridge are cut** (owner, 2026-12-08): 🔮 future.
>
> **Done when:**
> 1. A robot file may describe a joint by a standard **D-H** row. The D-H
>    6-DOF preset's FK equals the product A₁…Aₙ to 1e-9 on 1,000 random
>    poses, and `planar_3dof` rewritten in D-H gives the same FK as its
>    origin form (1e-9).
> 2. Every robot in `robots/` exports to **URDF** and imports back with the
>    same FK (1e-9, 1,000 poses). Three fixture URDFs (an industrial 6-axis
>    arm, a SCARA, one with unsupported elements) import to loadable robot
>    files, with a warning for each skipped element.
> 3. A robot whose links use **GLB** meshes loads and renders Z-up in the
>    viewer (Playwright), its collision still uses primitives, and a 1 MB
>    GLB loads in < 1 s.
> 4. In the **robot editor** (`/editor.html`) a user starts from a preset,
>    edits D-H rows, adds and removes joints (R or P, up to 8), sees the 3D
>    preview and the kinematic diagram (side, front, top) follow each edit
>    within 150 ms, saves, then opens the robot in the main app and moves it
>    by IK. Playwright; axe 0 violations.
> 5. In the **hardware setup** a user picks, per joint, board, link, CAN back
>    end, pins, CAN node id, encoder and gear ratio. Options come from the
>    connected device's capabilities, else the catalog; pin conflicts and
>    strapping pins are flagged in plain words. It saves a hardware profile
>    that loads with `use_profile`, and generates the owner's bench sketch
>    (equal to a golden file).
> 6. At least **3 new robots** pass the robot-file suite (load, home pose
>    collision-free, IK round trip, demo paths).
> 7. **Binary protocol v1** (`bin1`, [ADR-0020](adr/0020-binary-protocol-v1.md)):
>    500 Hz × 2 channels × `pos`, `vel`, `err` needs **≤ 25 %** of a 921,600
>    baud link (v0: 73 %, measured by P5-T9); the conformance suite passes in
>    `bin1` on FakeDevice and `native_device`; a device that doesn't offer
>    `bin1`, or `NACK`s it, keeps working in v0; the Mega build stays ≤ 75 %
>    RAM.

| Step | What | Status |
|---|---|---|
| 1 | Stubs (merged first, after Phase 5's P5-T1) | ✅ P6-T1 |
| 2 | Robot model: D-H, URDF import and export | ✅ P6-T2, P6-T3, P6-T4 (+ P6-H1) |
| 3 | GLB meshes | ✅ P6-T5 |
| 4 | Robot editor: backend API, page, kinematic diagram | ✅ P6-T6, P6-T7, P6-T8 |
| 5 | Per-joint hardware setup | ✅ P6-T9, P6-T10; the sketch on a real board: HT-20 |
| 6 | More robots | ✅ P6-T11; `dclab_arm` on the real arm: HT-21 |
| 7 | Binary protocol v1 (added 2026-12-08 after P5-T9's measurement) | 🟡 P6-T12, P6-T13 done in simulation; bench test HT-22 pending |

**Decisions** (by the owner's delegation of 2026-12-08; the owner may
overrule any of them):

| # | Question | Decision |
|---|---|---|
| 1 | A UI framework for the editor? (ROADMAP open decision #5) | [ADR-0016](adr/0016-robot-editor-ui.md): **framework-free**, on its own page `editor.html`, reusing `viewer/` |
| 2 | How does D-H fit the robot description? | [ADR-0017](adr/0017-dh-parameters-in-the-robot-description.md): `dh: {theta, d, a, alpha}` as an alternative to `origin`, standard convention, converted by the Python loader; one FK |
| 3 | Mesh formats; URDF scope | [ADR-0018](adr/0018-glb-meshes-and-urdf.md): GLB only, visual only (collision keeps primitives), served next to the robot file; a URDF subset, no xacro |
| 4 | Where the editor saves; how hardware setup works | [ADR-0019](adr/0019-editor-files-and-hardware-setup.md): a user data folder; options from capabilities, else a backend catalog (data); a profile `board` block; a sketch with the simple Arduino API (ADR-0015) |
| 5 | Binary protocol v1 (Phase 5 decision 6: v0 measured 73 % > 50 %) | [ADR-0020](adr/0020-binary-protocol-v1.md): COBS frames with v0's CRC-16; fixed structs for the fast messages (`TELEMETRY`, `SET_POSITION`, `SET_VELOCITY`, `HEARTBEAT`, `ACK`, `STOP`, `ESTOP`), the v0 JSON body for the rest; negotiated with `SET_ENCODING` after `HELLO_ACK`; back to v0 on reset, reconnect or watchdog |

Kinematics stays in Python ([ADR-0001](adr/0001-kinematics-in-python-backend.md)):
the editor sends a draft robot to the backend and draws the frames it gets
back. v6's JavaScript D-H code is copied for ideas only. No SAFETY.md
change. The device protocol changes only in Step 7: one new encoding
(`bin1`) and one message (`SET_ENCODING`), both additive; the message model
stays v0's.

```mermaid
flowchart LR
    subgraph Editor [editor.html]
        TBL["Joint table<br/>D-H · limits · presets"] --> PRE["3D preview<br/>(viewer/)"]
        TBL --> DIA["Kinematic diagram<br/>(SVG)"]
        HW["Hardware setup<br/>per joint"]
    end
    subgraph Backend [Python backend]
        ED["api/editor/<br/>validate · preview · save · urdf · meshes · catalog"]
        MOD["model/<br/>dh.py · loader · urdf_import.py · urdf_export.py"]
        CAT["hardware/catalog/*.yaml<br/>sketch.py"]
        ED --> MOD
        ED --> CAT
    end
    TBL <-->|"REST: draft → frames"| ED
    HW <-->|"REST: catalog, profile, sketch"| ED
    ED --> USR["~/.robotic_simulator/<br/>robots · profiles"]
```

**Layout** (new):

```
backend/src/robotic_simulator/
  model/dh.py, model/urdf_import.py, model/urdf_export.py
  api/editor/        robots.py · urdf.py · meshes.py · hardware.py   (one router)
  hardware/catalog/  boards, links, CAN back ends, drivers, encoders (YAML) + catalog.py
  hardware/sketch.py the simple-API sketch generator
frontend/editor.html, frontend/src/editor/
  main.ts · selection.ts · table/ · preview/ · diagram/ · hardware/
frontend/src/viewer/gltf.ts
robots/meshes/demo/*.glb (generated by tools/make_glb.py), robots/<new>.yaml
docs/ROBOT_EDITOR.md, docs/HARDWARE_SETUP.md
```

---

## Step 1: Stubs

### Tasks
- [x] **P6-T1** Phase 6's shared files, merged first (it needs P5-T1, which
  adds Phase 6's types to `messages.ts` and includes the empty
  `api/editor/` router in `api/app.py`):
  - `ROBOT_DESCRIPTION.md` (§4 `dh`, §3 `mesh` no longer 🔮, §12 the URDF
    subset, a new § for user robots) and `docs/schema/robot-description-0.1.json`.
  - `api/editor/__init__.py` (after P5-T1) aggregating `robots.py`,
    `urdf.py`, `meshes.py`, `hardware.py`, each a stub router answering 501.
  - Frontend: `vite.config.ts` (the `editor.html` entry), `editor.html`,
    `src/editor/main.ts` (tabs: Robot, Diagram, Hardware; each mounts a
    no-op), `src/editor/selection.ts` (the shared joint selection: v6's
    `joint-bus` idea), `src/api/rest.ts` (editor fetch functions, typed by
    `messages.ts`), `src/robots/types.ts` (mesh and dh in the parsed model).
  - `hardware/profiles/schema.py` + `docs/schema/hardware-profile-0.1.json`:
    the optional `board` block.

  **Types P5-T1 adds to `messages.ts` for Phase 6:** `ShapeJson` gains
  `{shape: "mesh", params: {uri, scale}}`; `JointJson` gains `dh?: {theta,
  d, a, alpha}`; `RobotSummary` gains `source: "builtin" | "user"`;
  `EditorDraft` (a robot file as JSON), `EditorProblem {path, message}`,
  `EditorPreview {frames: {name, matrix}[], joints: {name, origin, axis}[],
  problems}`, `UrdfImportResult {robot, warnings}`, `HardwareCatalogJson`,
  `PinProblem`, `SketchJson {filename, text}`.

### Acceptance
- Every CLAUDE.md check passes; the main app is unchanged; `/editor.html`
  opens with three empty tabs and axe 0 violations.
- The backend's robot model code is untouched by T1 (the schema and loader are T2's), so
  `dh` and `mesh` stay refused with a plain message until T2 merges.

### Module notes
- **Owner:** one window. **Protocol/HAL:** none. No Phase 6 file is owned
  by an open Phase 4 task (P4-T9 owns `frontend/src/ui/*` and `app/*`;
  the editor lives in `frontend/src/editor/`). The robot description
  gains `dh`, `mesh` (documented here).

## Step 2: Robot model, D-H and URDF

### Tasks
- [x] **P6-T2** The model accepts `dh` and `mesh`: `model/dh.py`,
  `model/schema.py`, `model/robot.py`, `model/loader.py`. Convert standard
  D-H rows to joint origins (ADR-0017), unit strings, mixed D-H and origin
  chains, `convention: modified` refused in plain words; the joint frames
  returned for the diagram. `mesh` visuals accepted (ADR-0018: relative
  `.glb` URI, no `..`; a warning when the link has no collision primitive).
- [x] **P6-T3** `model/urdf_import.py`: URDF (string) → robot file dict + warnings
  (ADR-0018 subset); fixtures in `backend/tests/data/urdf/`.
- [x] **P6-T4** `model/urdf_export.py`: loaded model → URDF string
  (ADR-0018 subset; end effectors as fixed joints; the hardware block as an
  XML comment).

### Acceptance
- T2: Done-when 1; a 7-row chain converts in < 1 ms; each error names the
  joint and field.
- T3: the three fixtures import; FK of the imported arm equals a reference
  URDF FK written in the test (1e-9); no network or file access outside the
  given string (an `<!ENTITY>` is refused).
- T4: every robot in `robots/` exports; the URDF is a tree with one root;
  its FK (the test's reference URDF FK) equals ours (1e-9, 1,000 poses).
  After T3 and T4 both merge, the coordinator's close run checks the full
  round trip (Done-when 2).

### Module notes
- **Owner:** `model`. **In:** robot files, URDF text; **out:** `RobotModel`,
  URDF text. **Depends on:** numpy, the standard XML parser. **Tests:**
  `test_dh.py`, `test_urdf_import.py`, `test_urdf_export.py`.

## Step 3: GLB meshes

### Tasks
- [x] **P6-T5** `viewer/gltf.ts` (load a GLB with three's `GLTFLoader`,
  rotate Y-up → Z-up once, apply `scale` and the shape's origin, cache by
  URI), `viewer/buildRobot.ts` and `viewer/parts.ts` (mesh visuals; while
  loading, the link's collision primitives are drawn),
  `api/editor/meshes.py` (`GET /api/robots/{name}/meshes/{path}`: only
  files under the robot's `meshes/`, no `..`, `model/gltf-binary`),
  `tools/make_glb.py` (a pure-Python GLB writer) and demo meshes in
  `robots/meshes/demo/`.

### Acceptance
- Done-when 3; a request for `../` or an absolute path → 404; a broken GLB
  shows the primitives and a plain-words warning, not a blank link.
- The v4 self-test and every Phase 1.5–4 e2e spec still pass (no robot
  changes its look unless it asks for a mesh).

### Module notes
- **Owner:** `frontend.viewer`, the mesh route. **Depends on:** `three`
  (already installed). **Tests:** `gltf*.test.ts`, `meshes.spec.ts`,
  `test_meshes_api.py`.

## Step 4: Robot editor

### Tasks
- [x] **P6-T6** Editor backend: `api/editor/robots.py` (`POST
  /api/editor/validate` → problems; `POST /api/editor/preview` → frames for
  a draft at a joint vector; `PUT/DELETE /api/editor/robots/{name}` in the
  user folder; presets from v6: 6-DOF, SCARA, custom), `api/editor/urdf.py`
  (`POST /api/editor/urdf/import`, `GET /api/editor/robots/{name}.urdf`),
  `model/catalog.py` (built-in + user robots, ADR-0019 folder and name
  rules, atomic writes).
- [x] **P6-T7** Editor page: `src/editor/table/` (robot type, joints R/P up
  to 8, D-H or origin rows, limits; add, remove, reorder; units in
  degrees/mm with the app's formatting), `src/editor/preview/` (the 3D
  preview from `viewer/`, D-H frames drawn x red, y green, z blue; manual,
  and demo sweep modes; the selected joint highlighted), Save / Save as /
  Import URDF / Export URDF, unsaved-changes guard.
  `docs/ROBOT_EDITOR.md` (a beginner's walk-through).
- [x] **P6-T8** Kinematic diagram: `src/editor/diagram/` (SVG, side, front
  and top views from the backend's frames; standard symbols: revolute axis
  toward the viewer = circle with a dot, in the plane = cylinder, prismatic
  = sleeve, hatched base, gripper tool; the shared selection; labels and a
  text table of the frames for screen readers).

### Acceptance
- T6: validate and preview answer in < 50 ms for an 8-joint draft; a save
  can't escape the user folder or overwrite a built-in robot (tests with
  `../`, absolute paths, reserved names); a saved robot appears in `GET
  /api/robots` with `source: "user"`.
- T7: Done-when 4 (`editor.spec.ts`), including Import URDF of a fixture and
  Export URDF download.
- T8: the diagram's joint positions equal the backend frames projected (unit
  tests on the projection, 1e-9); `diagram.spec.ts` checks the symbols per
  joint type and that selecting a joint in the table highlights it in the
  diagram; axe 0 violations.

### Module notes
- **Owners:** `api.editor`, `model.catalog`, `frontend.editor`. **In:**
  drafts, URDF; **out:** frames, files. **Depends on:** T1, T2 (preview of
  D-H), T3/T4 (URDF endpoints). **Protocol/HAL:** none.

## Step 5: Per-joint hardware setup

### Tasks
- [x] **P6-T9** Backend: `hardware/catalog/*.yaml` + `hardware/catalog.py`
  (boards ported from v6's `hw-catalog.js` as data: ESP32, ESP32-S3,
  ESP32-C3, FireBeetle 2 ESP32-E, plus the Phase 4 reference boards; links;
  CAN back ends TWAI and MCP2515 with their pins and crystals; drivers
  `odrive_can`, step/dir, PWM H-bridge; encoders), pin checks (GPIO exists,
  input-only, reserved, strapping, used twice), `hardware/sketch.py` (a
  sketch with the simple Arduino API, ADR-0015), `api/editor/hardware.py`
  (`GET /api/editor/hardware/catalog`, `POST …/check`, `PUT
  /api/editor/profiles/{name}`, `POST …/sketch`), `docs/HARDWARE_SETUP.md`
  (the profile `board` block, the catalog, how to add a board).
- [x] **P6-T10** UI: `src/editor/hardware/`: a card per joint (board, link,
  CAN back end, pins, CAN node id, driver, encoder, gear ratio, direction)
  built from the catalog, or from the connected device's `CAPABILITIES`
  when one is connected (read with the existing `hw.*` WebSocket messages);
  problems in plain words next to the field; Save profile, Download sketch.

### Acceptance
- T9: the owner's bench (FireBeetle 2 ESP32-E, MCP2515 CS 5, SPI 18/19/23,
  250 kbit/s, 8 MHz; ODrive node 2; gear 100) gives a profile that
  `use_profile` loads and a sketch equal to `backend/tests/data/sketch/owner_bench.ino`;
  pin 6 on an ESP32 → "used by the flash chip"; CS on an input-only pin →
  refused.
- T10: Done-when 5 (`hardware-setup.spec.ts` against FakeDevice and the
  catalog); the UI code names no board (it renders the catalog).

### Module notes
- **Owners:** `hardware.catalog`, `hardware.sketch`, `hardware.profiles`
  (the `board` block), `frontend.editor.hardware`. **Depends on:** T1;
  ADR-0015's API names (P5-T12) for the golden sketch. **Protocol/HAL:**
  none (the `board` block is never sent to a device).

## Step 6: More robots

### Tasks
- [x] **P6-T11** New robot files: `dh_6dof.yaml` (v6's 6-DOF preset in
  D-H), `cartesian_gantry.yaml` (3 prismatic joints), `dclab_arm.yaml` (a
  2–3 joint arm like the owner's bench, 1:100 gearing in its `hardware`
  block, demo GLB meshes from `robots/meshes/dclab/`), each with limits,
  collision primitives, an IK block and demo paths.

### Acceptance
- Done-when 6 (`test_robots_phase6.py`); the main app lists them; the
  Phase 1.5–4 e2e specs still pass (they pick robots by name).

### Module notes
- **Owner:** `robots/`. **Depends on:** T2 (D-H), T5 (meshes).

## Step 7: Binary protocol v1

Added on 2026-12-08: P5-T9 measured v0 at 73 % of a 921,600 baud link for
500 Hz × 2 channels × `pos`, `vel`, `err` (63 % for real lines), over the
50 % rule of Phase 5 decision 6. Design: [ADR-0020](adr/0020-binary-protocol-v1.md).
This step touches device and backend files only; the editor steps don't
depend on it, and it doesn't depend on them.

### Tasks
- [x] **P6-T12** v1 spec, Python codec and host side:
  - DEVICE_PROTOCOL.md §8: `bin1` no longer 🔮. Type ids, the layout of each
    fast message, the drop reasons (`cobs`, `crc`, `length`, `unknown_type`),
    `SET_ENCODING` in §3, `bin1` in `HELLO_ACK`'s `encodings`, the fallback
    rules in §5.
  - `hardware/protocol/cobs.py`, `hardware/protocol/bin1.py`: encode and
    decode to the same message objects as `json0.py`; `messages.py` gains
    `SET_ENCODING`.
  - `tools/make_protocol_vectors.py` writes `bin1` vectors next to the v0
    ones (`firmware/test/vectors/`), so the firmware tests the same bytes.
  - FakeDevice speaks `bin1` when asked (`encodings` option, on by default),
    goes back to v0 on its watchdog.
  - The device client negotiates: `SET_ENCODING` when `bin1` is offered and
    not turned off; stays on v0 on `NACK` or timeout; its log shows decoded
    messages.
  - `tools/measure_bandwidth.py` and `test_bandwidth.py` gain the `bin1`
    tables; decision line: 2 × 3 at 500 Hz ≤ 25 %.
- [x] **P6-T13** Firmware `bin1`: COBS and `bin1` codec in
  `RoboSimDevice/src/protocol/`, the framer picking the encoding after
  `SET_ENCODING`, back to v0 on reset, reconnect and watchdog; `ROBOSIM_BIN1`
  build flag (default on); native tests against the shared vectors; the
  firmware conformance tests (`native_device`) run in both encodings; the
  `--native` bandwidth measurement in `bin1`.

### Acceptance
- Done-when 7. Python: every v0 vector has a `bin1` twin that round-trips;
  random byte streams and truncated or corrupted frames never raise, only
  drop and count; a COBS stream resyncs at the next `0x00`.
- FakeDevice and `native_device`: the conformance suite passes in v0 and in
  `bin1`; `STOP`, `ESTOP` and the watchdog behave identically in both (same
  tests, run twice); a host that stops mid-`bin1` sees the channels stop
  within `watchdog_ms` and opens a new v0 session.
- `SET_ENCODING` refused (`NACK`) or a device without `bin1`: the session
  stays in v0 and every Phase 2–5 test still passes.
- PlatformIO: every env builds; `native` and `native_device` tests pass;
  Mega RAM ≤ 75 % (with `ROBOSIM_BIN1=0` if it doesn't fit).
- `bin1`, 2 × 3 at 500 Hz: ≤ 25 % of 921,600 baud, worst case and
  `--native`.

### Module notes
- **Owner:** `hardware/protocol/` and the device client (T12),
  `firmware/lib/RoboSimDevice/src/protocol/` (T13).
- **Inputs/outputs:** the same message objects as v0, in and out; bytes on
  the transport. **Depends on:** P5-T9 (vectors, measurement, §8), P5-T6
  (device client), the P5-T4 fix (FakeDevice), P5-T11 (`native_device`).
- **Protocol/HAL:** the device protocol gains the `bin1` encoding and
  `SET_ENCODING` (additive; v0 devices unchanged). No HAL, WebSocket API,
  frontend or SAFETY.md change.
- **Tests:** shared vectors; Python codec, fuzz and client tests; firmware
  native tests; conformance in both encodings; HT-22 on the owner's bench.

## Results

Closed 2026-12-08 as 🟡 **done in simulation, bench tests pending**. Every
task runs on the PC: in the browser, against FakeDevice, and with the
firmware's PC build (`native`, `native_device`). Nothing was flashed to a
board.

| Task | PR | Notes |
|---|---|---|
| P6-T1 stubs | #76 | |
| P6-T2 D-H and mesh in the model | #81 | P6-H1 (#88): review fixes |
| P6-T3 URDF import | #82 | P6-H1 (#88): the import is linear in the number of links and size-capped (5 million characters, 2,000 links or joints) |
| P6-T4 URDF export | #83 | |
| P6-T5 GLB meshes | #87 | |
| P6-T6 editor backend | #89 | |
| P6-T7 editor page | #105 | Joint table, 3D preview, Save / Save as / Import URDF / Export URDF, unsaved-changes guard; [ROBOT_EDITOR.md](ROBOT_EDITOR.md). Redraw after an edit: 13–26 ms (rule: < 150 ms) |
| P6-T8 kinematic diagram | #101 | Side, front and top SVG views, standard symbols, a frames table for screen readers; projection equal to the backend frames to 1e-9 |
| P6-T9 hardware catalog, pin checks, sketch generator | #103 | [HARDWARE_SETUP.md](HARDWARE_SETUP.md). The sketch's ODrive current limit is a `FILL IN` placeholder at 0: the board refuses to start until the owner sets it |
| P6-T10 hardware setup UI | #106 | The owner's bench gives a profile and a sketch equal to the golden files (`backend/tests/data/sketch/owner_bench.*`) |
| P6-T11 robots `dh_6dof`, `cartesian_gantry`, `dclab_arm` | #102 | `dclab_arm`'s `direction` and `zero_offset` must be checked on the real arm (HT-21) |
| P6-T12 `bin1`: spec, Python codec, FakeDevice, client | #107 | 2 channels × 3 fields at 500 Hz: 41-byte frames, **22.2 %** of 921,600 baud (rule: ≤ 25 %; v0 was 73 %) |
| P6-T13 firmware `bin1`, `ROBOSIM_BIN1` flag (on by default) | #108 | `native` tests 228/228; conformance in `bin1` 32/32 on pty and TCP; all 11 envs build; Mega RAM 75.0 % (6140 of the 6144-byte budget): **4 bytes of headroom** |

**Decisions taken during the phase** (by the owner's delegation; the owner may
overrule any of them; ADR-0020 lists the protocol ones under
[*Amendments 2026-12-08*](adr/0020-binary-protocol-v1.md#amendments-2026-12-08)):
- `bin1` setpoints are float64, so the limit check stays exact; telemetry
  values are float32.
- `TELEMETRY` carries a channel count byte `n` (a 2 × 3 frame is 41 bytes,
  not 40).
- An E-stop is reported as `FAULT ESTOP`, not as a separate message.
- Two more drop reasons: `version` and `invalid`.
- Connect order: `HELLO`, `GET_CAPABILITIES`, `STOP` (disable), `GET_STATUS`,
  `SET_TELEMETRY`, then `SET_ENCODING`. The `STOP` goes first, in v0, so it
  never waits behind a `SET_ENCODING` that may time out.
- A lost `SET_ENCODING` ACK: the host goes silent until the device's
  watchdog has fired (the device is back in v0), then says `HELLO` again in v0.
- The sketch generator never guesses an ODrive current limit: it writes `0`
  with a `FILL IN` mark, and with 0 the board doesn't start and says why.

**Review note:** at the owner's request ("skip the review, we need to go
fast"), #101–#108 merged on green CI without a review. #107 got one
coordinator change before merging: `STOP` before `SET_ENCODING` on connect.
The bench tests HT-20…HT-22 cover the device side on real hardware.

**For the owner:**
- Run HT-20, HT-21 and HT-22 (below, and in
  [HARDWARE_TESTS.md](HARDWARE_TESTS.md)).
- Before flashing a generated sketch: set each ODrive's current limit (the
  `FILL IN` constant, `0` until you do).
- Before a motor turns: check `dclab_arm`'s `direction` and `zero_offset` on
  the real arm (HT-21).

**Follow-ups** (not in Phase 6):
- The Mega build has **4 bytes** of RAM left under its 75 % budget. The next
  firmware feature on the Mega needs memory found first, or that env builds
  with `ROBOSIM_BIN1=0`.
- Small code loose ends found while closing the phase: a cleanup PR, P6-H2.

## Hardware tests (owner only)

Copied into [HARDWARE_TESTS.md](HARDWARE_TESTS.md) at phase close (2026-12-08).

| ID | Test | Needs |
|---|---|---|
| HT-20 | The hardware setup's sketch for the owner's bench, flashed: HT-10 (Phase 5) passes with it | P5 HT-10 |
| HT-21 | `dclab_arm` with the saved profile: enable, jog each joint ±5°, the model follows the encoders | HT-20 |
| HT-22 | The owner's ESP32 + ODrive bench over USB at 921,600 baud in `bin1`: 500 Hz × 2 channels × `pos`, `vel`, `err` for 60 s with no dropped frames; unplug the USB cable mid-stream, the motors stop within `watchdog_ms`, reconnect starts in v0 | P5 HT-10 |

## Follow-ups (🔮 future, not in Phase 6)

- STEP assembly import keeping the hierarchy (cut 2026-12-08).
- ROS 2 bridge (rosbridge protocol) (cut 2026-12-08).
- STL/DAE meshes, xacro, the modified D-H convention.
- Run-time pin configuration over the protocol (ADR-0019 option 3).

## Risks

| Risk | Mitigation |
|---|---|
| The editor and Phase 5 both touch the main app at once | ADR-0016: the editor is its own page; P5-T1 owns every shared file |
| D-H conversion subtly wrong | Two independent checks: A₁…Aₙ product, and an origin-form robot rewritten in D-H |
| URDF files from the wild use features we skip | Warnings name every skipped element; fixtures include one with unsupported parts |
| A crafted URDF or path reads files | Standard XML parser with no external entities; the mesh and save routes refuse `..` and absolute paths (tests) |
| Pin rules drift from the firmware | The catalog is data with a test per board; HT-20 on the real board |
| Large GLBs slow the viewer | Size warning above 5 MB; primitives drawn while loading |
| v1 and v0 drift apart, or a framing bug loses sync | One set of vectors for both codecs and the firmware; conformance run in both encodings; COBS resyncs at the next `0x00`; the watchdog returns the device to v0 |
| Step 7 edits files Phase 5 owns | Each such file is taken only after its Phase 5 task merged (the "after" notes on the board) |

---

## Task board

Claim with `mkdir /home/den/Documents/RS-status/claims/<ID>` once every
task it depends on is MERGED. Edit only the files your task owns, plus its
tests. Any other doc change goes under "Requests" in the PR.

| ID | Task | Files it owns | Depends on | Branch |
|---|---|---|---|---|
| P6-T1 | Stubs | `docs/ROBOT_DESCRIPTION.md`, `docs/schema/robot-description-0.1.json`, `docs/schema/hardware-profile-0.1.json`, `api/editor/*` (after P5-T1; each file owned by its task after), `hardware/profiles/schema.py`, `frontend/vite.config.ts`, `frontend/editor.html`, `frontend/src/editor/{main,selection}.ts`, `frontend/src/api/rest.ts`, `frontend/src/robots/types.ts` | P5-T1 | feat/p6-t1-stubs |
| P6-T2 | D-H and mesh in the model | `model/{dh,schema,robot,loader}.py`, `backend/tests/test_dh.py`, `backend/tests/test_model_mesh.py` | T1 | feat/p6-t2-dh |
| P6-T3 | URDF import | `model/urdf_import.py`, `backend/tests/test_urdf_import.py`, `backend/tests/data/urdf/*` | T1 | feat/p6-t3-urdf-import |
| P6-T4 | URDF export | `model/urdf_export.py`, `backend/tests/test_urdf_export.py` | T1 | feat/p6-t4-urdf-export |
| P6-T5 | GLB meshes | `frontend/src/viewer/{gltf,buildRobot,parts}.ts`, `api/editor/meshes.py`, `tools/make_glb.py`, `robots/meshes/demo/*`, `frontend/tests/unit/gltf*.test.ts`, `frontend/tests/e2e/meshes.spec.ts`, `backend/tests/test_meshes_api.py` | T1, T2 (for its e2e) | feat/p6-t5-glb |
| P6-T6 | Editor backend | `api/editor/robots.py`, `api/editor/urdf.py`, `model/catalog.py`, `backend/tests/test_editor_api.py` | T1, T2, T3, T4 | feat/p6-t6-editor-api |
| P6-T7 | Editor page | `frontend/src/editor/table/*`, `frontend/src/editor/preview/*`, `frontend/src/editor/editor.css`, `frontend/tests/unit/editor*.test.ts`, `frontend/tests/e2e/editor.spec.ts`, `docs/ROBOT_EDITOR.md` | T1, T6 (for its e2e) | feat/p6-t7-editor-ui |
| P6-T8 | Kinematic diagram | `frontend/src/editor/diagram/*`, `frontend/tests/unit/diagram*.test.ts`, `frontend/tests/e2e/diagram.spec.ts` | T1, T6 (for its e2e) | feat/p6-t8-diagram |
| P6-T9 | Hardware catalog, checks, sketch | `hardware/catalog/*`, `hardware/catalog.py`, `hardware/sketch.py`, `api/editor/hardware.py`, `backend/tests/test_hw_catalog.py`, `backend/tests/test_sketch.py`, `backend/tests/data/sketch/*`, `docs/HARDWARE_SETUP.md` | T1, P5-T12 (golden sketch) | feat/p6-t9-hw-catalog |
| P6-T10 | Hardware setup UI | `frontend/src/editor/hardware/*`, `frontend/tests/unit/hwsetup*.test.ts`, `frontend/tests/e2e/hardware-setup.spec.ts` | T1, T9 | feat/p6-t10-hw-setup-ui |
| P6-T11 | More robots | `robots/dh_6dof.yaml`, `robots/cartesian_gantry.yaml`, `robots/dclab_arm.yaml`, `robots/meshes/dclab/*`, `backend/tests/test_robots_phase6.py` | T2, T5 | feat/p6-t11-robots |
| P6-T12 | Protocol v1: spec, Python codec, host side | `hardware/protocol/{cobs,bin1}.py`, `backend/tests/test_protocol_bin1.py`, `backend/tests/test_client_bin1.py`, `hardware/protocol/messages.py`, `docs/DEVICE_PROTOCOL.md`, `tools/make_protocol_vectors.py`, `firmware/test/vectors/*`, `tools/measure_bandwidth.py`, `backend/tests/test_bandwidth.py` (after P5-T9), `hardware/devices/client.py` (after P5-T6), `hardware/devices/fake.py` (after the P5-T4 fix) | P5-T9, P5-T6, P5-T4 fix | feat/p6-t12-protocol-v1 |
| P6-T13 | Firmware `bin1` | `firmware/lib/RoboSimDevice/src/protocol/{cobs,bin1}.*` (new), `firmware/lib/RoboSimDevice/src/protocol/{framer,decoder,encoder}.*`, `firmware/lib/RoboSimDevice/src/device/*` (after P5-T9), `firmware/test/test_protocol_bin1/*`, `backend/tests/test_firmware_bin1.py`, `firmware/platformio.ini` (the `ROBOSIM_BIN1` flag, after P5-T12) | T12, P5-T11, P5-T12 | feat/p6-t13-fw-bin1 |

Paths under `api/`, `model/` and `hardware/` are in
`backend/src/robotic_simulator/`. The coordinator owns this plan,
`docs/ROADMAP.md`, `docs/ARCHITECTURE.md`, `docs/README.md`, `README.md`,
`CLAUDE.md`, `docs/HARDWARE_TESTS.md` and the ADRs.

**Waves:** (P5-T1) → T1 → T2, T3, T4, T5, T8, T9 → T6, T7, T10, T11.
Step 7 on its own: (P5-T9, P5-T6, the P5-T4 fix) → T12 → (P5-T11, P5-T12) → T13.

**Shared files with Phase 5:** P5-T1 owns `messages.ts` (with Phase 6's
types, listed in Step 1), `schemas.py`, `ws_examples.json`,
`WEBSOCKET_API.md`, `api/app.py`, `package.json`, `pyproject.toml`,
`index.html` (the "Robot editor" link), `main.ts` and `platformio.ini`.
Phase 6 needs no new dependency. Nobody edits `styles.css`. Phase 5 never
touches the files on this board, except the Phase 5 files Step 7 takes over
once their Phase 5 task has merged (marked "after P5-Tn").

**Merging:** the owner's fast rules of 2026-12-08: green CI, mergeable, one
`LGTM (wN)` or `LGTM (wN-sub)` from someone who didn't write it.
