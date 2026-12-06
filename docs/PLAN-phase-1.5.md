# 🧱 Phase 1.5: Foundation, the detailed plan

> **Why this phase exists:** v4 works, but only for two robots, each
> hardcoded in four places (Python FK/IK, two mesh builders, the joint
> update). Building hardware support on top of that would mean doing
> everything twice. This phase makes the platform **generic** first.
>
> **Done when:** a new robot (e.g. a 3-DOF planar arm) works by adding only
> `robots/<name>.yaml`, with no code changes.

| Step | What | Status |
|---|---|---|
| 1 | Restructure + upgrade, with no behaviour change | ✅ done (branch `refactor/phase-1.5-step-1`) |
| 2 | Robot description + convert the two robots | 📋 next |
| 3 | Generic FK + generic mesh builder | 📋 |
| 4 | Generic IK | 📋 |
| 5 | Joint-state source, sessions, WebSocket | 📋 |

Each step is its own branch and pull request. Each one leaves the app working.

---

## Step 1: Restructure and upgrade (no behaviour change)

**Goal:** the same app as v4, now in a maintainable layout. Kinematics and
geometry are unchanged, and **v4 conventions (Y-up) are kept** so results
compare one-to-one.

### Tasks
- [x] **Backend package** `backend/` (`pyproject.toml`, Python ≥ 3.11, ruff, pytest)
  - [x] `math3d.py` ← v4 `Vec3`, `Mat4`, `solve_linear` (verbatim first)
  - [x] `kinematics/legacy_articulated.py`, `legacy_scara.py` ← v4 engines (verbatim, renamed)
  - [x] FastAPI app serving `GET /api/config`, `POST /api/ik`, `POST /api/fk` exactly as v4, plus `POST /api/report` for the self-test ([ADR-0005](adr/0005-backend-fastapi-websocket.md), accepted)
  - [x] CLI entry point `robotic-simulator` (opens the browser like v4, with `--no-browser`, `--port`)
- [x] **Golden baselines** `tools/make_v4_baselines.py`: runs the *legacy* engines on fixed joint vectors and IK targets and writes `backend/tests/golden/v4_fk_ik.json`
- [x] **Frontend** `frontend/` (Vite + TS strict, [ADR-0004](adr/0004-frontend-vite-typescript.md))
  - [x] Port the v4 script into modules: `viewer/`, `robots/legacyArticulated.ts`, `robots/legacyScara.ts`, `collision/`, `ui/`, `api/`, `selftest/`, and `app/` (state, main loop, paths)
  - [x] Three.js current version + OrbitControls from `three/addons`; re-tune lights for the new colour management
  - [x] Tailwind v4 + Lucide + fonts from npm (no CDN). Apply the [UI design](UI_DESIGN.md) tokens
  - [x] Vite proxy `/api` → `:8000`
- [x] **Self-test automation:** Playwright opens `/?selftest=1` and compares to `legacy/v4/robot_visualizer_4_selftest.json`
- [x] GitHub Actions CI: ruff, pytest, `tsc --noEmit`, eslint, vitest, Playwright

### Acceptance
- pytest: legacy engines in the package match the golden file **exactly**
- Self-test: FK deviation < 0.001 mm, path errors and interference counts equal to the v4 report
- The app looks and behaves like v4 (plus the new styling), and works offline

### Result (2026-12-06)
- ✅ pytest: 446 FK cases and 1,390 IK steps from the v4 file match exactly (`backend/tests/test_legacy_golden.py`).
- ✅ Playwright self-test: drawn vs backend FK < 0.001 mm; part counts, home contacts,
  all 17 sweep pair counts, and every path's max error / clamped / interference count equal the v4 report.
- ✅ Vitest: the drawn TCP matches the golden FK on every in-limit case; TS paths match the Python port.
- ✅ Smoke test: no requests leave localhost (no CDN), both themes, both robots, both modes.
- 🟡 CI workflow written (`.github/workflows/ci.yml`); it first runs when the branch is pushed.
- Lights were re-tuned for three.js r187 (v4 intensities × π for physically based units;
  the point light keeps v4's linear falloff). `PCFSoftShadowMap` was removed upstream, so `PCFShadowMap` is used.

### Module notes
**Owner:** all modules (moves only). **Protocol / HAL impact:** none.

---

## Step 2: Robot description and conversion to Z-up

**Goal:** robots are described by data ([spec](ROBOT_DESCRIPTION.md)).

### Tasks
- [ ] `model/` loader: YAML → pydantic models → validation → SI unit parsing (`"90deg"`, `"150mm"`) → `RobotModel` tree with `joint_order`
- [ ] JSON Schema published at `docs/schema/robot-description-0.1.json` (useful for editor autocompletion)
- [ ] Friendly validation errors with file:line and "did you mean" ([§11](ROBOT_DESCRIPTION.md#11-validation-errors))
- [ ] `robots/articulated.yaml` and `robots/scara.yaml`, converted from v4 `ROBOT_GEOMETRY` **and** the v4 mesh builders (every box, cylinder and hull, with materials)
- [ ] `robots/two_link_arm.yaml`, a beginner example
- [ ] `GET /api/robots`, `GET /api/robots/{name}`

### Acceptance
- Loader tests: valid files load; each kind of invalid file gives the expected error message
- The frame conversion test: v4 points mapped as (x, y, z)_v4 → (x, −z, y)_new match the converted model's link origins at home

### Module notes
**Owner:** `model`. **Inputs:** YAML. **Outputs:** `RobotModel`, JSON for the
frontend. **Depends on:** `math3d`. **Protocol / HAL impact:** reserves the
`hardware` block only.

---

## Step 3: Generic FK and mesh builder

### Tasks
- [ ] `kinematics/fk.py`: walk the tree → world transform per link and per end effector (numpy, vectorised where useful)
- [ ] `frontend/src/viewer/buildRobot.ts`: description → `THREE.Group` tree, with shapes from §3 of the spec and the Y-up root rotation
- [ ] Generic joint update: revolute → `quaternion.setFromAxisAngle(axis, q)`; prismatic → `position = origin + axis·q`
- [ ] Delete the legacy robot builders and the hardcoded `updateRobot3DMesh`
- [ ] Self-test reads its sample joints from the description instead of hardcoded lists

### Acceptance
- Generic FK equals the legacy FK (after the frame conversion) to < 1e-9 m on 1,000 random in-limit poses, for both robots
- The browser self-test passes with the generic builder: FK deviation < 0.001 mm, and interference sweep counts equal to v4

### Module notes
**Owner:** `kinematics.fk`, `frontend.viewer`. **Protocol / HAL impact:** none.

---

## Step 4: Generic IK

### Tasks
- [ ] `kinematics/jacobian.py`: revolute column `[a × (p_ee − p_j); a]`, prismatic column `[a; 0]`
- [ ] `kinematics/ik_dls.py`: the v4 DLS generalised (seeds, damping, step limit, joint clamping, optional orientation: `none`, `tool_down` or `full`)
- [ ] Workspace pre-projection (`keepout_cylinders`, `floor_clearance`) from the `ik.workspace` block
- [ ] `kinematics/plugins/scara_analytic.py`: the v4 analytic solver behind the plugin registry
- [ ] `IKResult` dataclass: `q, ok, error_m, tilt_rad, clamped, requested, target, iterations, ms`

### Acceptance
- On the v4 path samples (circle, box, Lissajous; 180 each): max error ≤ v4 (0.02 mm for 6-DOF, 0 for SCARA), no clamping, no interference
- IK→FK round trip on 1,000 random reachable targets: 99.5% within 0.1 mm
- 6-DOF solve under 5 ms median (60 Hz interactive)

### Module notes
**Owner:** `kinematics.ik`. **Depends on:** `fk`, `model`. **Protocol / HAL impact:** none.

---

## Step 5: Joint-state source, sessions, WebSocket

### Tasks
- [ ] `joints/source.py` (`JointStateSource`) and `joints/simulated.py` (velocity-limited motion, so simulated moves look realistic)
- [ ] `session/`: one `RobotSession` per WebSocket; no global engine state (fixes v4's tabs overwriting each other)
- [ ] `WS /ws` with the session, kinematics and state messages from [WEBSOCKET_API.md](WEBSOCKET_API.md) §2–4
- [ ] Frontend `api/ws.ts` client with reconnect, and typed messages in `api/messages.ts`
- [ ] Remove the legacy REST endpoints `/api/ik` and `/api/fk`

### Acceptance
- Contract test: every message type round-trips through pydantic and the TS types
- Two browser tabs with different robots don't affect each other
- **The phase acceptance:** add `robots/planar_3dof.yaml`; it loads, moves, solves IK and passes the self-test with **zero code changes**

### Module notes
**Owner:** `joints`, `session`, `api`. **Protocol / HAL impact:** defines
`JointStateSource`, which `HardwareJoints` implements in Phase 3.

---

## Risks

| Risk | Mitigation |
|---|---|
| The Three.js upgrade changes the look | Re-tune lights in Step 1; screenshot comparisons in Playwright |
| Generic DLS is slower than the hand-tuned v4 | numpy, vectorised Jacobian; keep the analytic plugins |
| Frame conversion mistakes | A dedicated conversion test in Step 2; triads drawn in the viewer |
| Scope creep (robot editor UI, hardware) | Not in this phase. Write it down in ROADMAP and move on |
