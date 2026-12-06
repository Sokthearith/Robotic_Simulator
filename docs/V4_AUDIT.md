# 🔍 v4 Prototype Audit

> An inspection of `legacy/v4/robot_visualizer_4.py` on 2026-12-06. It
> records what exists, what's good, and what has to change. v4 is **frozen**
> as the reference implementation and the source of regression baselines.

![v4 robots in folded poses](assets/v4-folded-poses.png)

## What it is

One Python file (~1,900 lines), with no dependencies:

| Part | Lines | What it does |
|---|---|---|
| `ROBOT_GEOMETRY` | 50–96 | Link lengths, joint limits, home pose and workspace for 2 robots |
| `Vec3`, `Mat4`, `solve_linear` | 103–230 | Pure-Python 3D math |
| `KinematicsEngine6DOF` | 239–420 | FK chain; weighted DLS IK with tool-down orientation, pedestal keep-out, reach clamping, two seeds |
| `KinematicsEngineSCARA` | 424–545 | Analytical FK/IK, choosing the feasible elbow branch closest to the current pose |
| Embedded HTML/JS | 558–1775 | Three.js r128 viewer, hand-built meshes, sampled-surface interference check, sliders, IK target, paths, trail, themes, self-test |
| HTTP server | 1776–1899 | `GET /`, `GET /api/config`, `POST /api/ik`, `POST /api/fk`, `POST /api/report` |

## What's good (keep it)

- ✅ **The geometry dict is the single source** for solvers and meshes. That's
  the seed of the universal description.
- ✅ **The self-test** checks that drawn and computed TCPs agree (< 0.001 mm),
  sweeps joints for interference, and runs IK along paths.
- ✅ **The IK is careful:** reach shell, keep-out zone, floor clearance,
  closest-pose fallback, and minimal joint motion between solutions.
- ✅ **Collision checking on the drawn meshes,** so what you see is what's checked.
- ✅ **A clean revision history** in the docstring, with conflicts fixed in v4.

## Self-test results (`robot_visualizer_4_selftest.json`)

| | 6-DOF arm | SCARA |
|---|---|---|
| Collision parts | 38 | 19 |
| FK drawn vs computed, max deviation | 0.00069 mm | 0.00075 mm |
| Joint sweep poses / pair types colliding | 5,832 / 17 | 1,050 / 0 |
| Paths (circle, box, Lissajous): max error | ≤ 0.02 mm | 0 mm |
| Paths: clamped / interference | 0 / 0 | 0 / 0 |

The 17 colliding pair types on the 6-DOF arm (e.g. finger ↔ floor, finger ↔
pedestal) appear at extreme joint combinations. That's expected for a full
sweep, but **manual mode allows those poses**: they're only coloured red.

## What must change

| # | Problem | Fixed in |
|---|---|---|
| 1 | Robot-specific code in 4 places (`chain()`, `build6DOFArmMesh`, `buildSCARAMesh`, `updateRobot3DMesh`) | Phase 1.5 Steps 2–4 |
| 2 | Global stateful engines: browser tabs overwrite each other | Step 5 |
| 3 | Y-up world, mixed units in the API (`q_ui` in deg/mm, `q_raw` in rad/m) | Step 2 ([ADR-0002](adr/0002-frames-and-units.md)) |
| 4 | Frontend embedded in a Python string, so it can't be linted or tested | Step 1 ([ADR-0004](adr/0004-frontend-vite-typescript.md)) |
| 5 | CDN dependencies (Three r128 from 2021, Tailwind CDN, `lucide@latest`), so it breaks offline | Step 1 |
| 6 | Only browser-based tests | Step 1 (pytest + Playwright) |
| 7 | Collision checking is visual-only and in the browser | Phase 2 (backend check, [SAFETY](SAFETY.md)) |
| 8 | `robot_type` silently defaults to `"scara"` on the API | Step 5 (validated messages) |
