# Working on Robotic_Simulator (instructions for AI assistants and contributors)

Read [`docs/README.md`](docs/README.md) first. The project goals are in
[`docs/PROJECT_SPEC.md`](docs/PROJECT_SPEC.md) and the status of every phase is in
[`docs/ROADMAP.md`](docs/ROADMAP.md) (Phases 1.5–6 and 8 are closed; Phase 7 is done
in simulation with its bench tests open; the owner decides what comes next).

## Ground rules

1. **Inspect before changing.** Read the existing code and the relevant doc
   before proposing a change. Don't rewrite what can be reused.
2. **One milestone at a time.** Never try to implement the whole roadmap in
   one go. Work on the current step of the active plan.
3. **Use status labels honestly.** Every feature is ✅ implemented, 🟡 partial,
   📋 planned, or 🔮 future. Never describe planned work as done. When a step
   finishes, update its status in `docs/ROADMAP.md` and the plan.
4. **For every new feature, state:** which module owns it, its inputs and
   outputs, what it depends on, how it is tested, and whether it changes the
   device protocol or the hardware abstraction.
5. **Architecture changes need an ADR.** Before an irreversible or
   cross-module decision, write `docs/adr/NNNN-title.md` with status
   *Proposed* and ask the user. Only mark it *Accepted* once the user agrees.
6. **Keep docs in step with code.** If a change alters an interface described
   in `docs/` (robot description, WebSocket API, device protocol, hardware
   API), update that doc in the same change.

## Architecture invariants (see [ARCHITECTURE.md](docs/ARCHITECTURE.md))

- **Kinematics lives in Python** (`backend/`). The browser renders and takes
  input; it never computes FK/IK ([ADR-0001](docs/adr/0001-kinematics-in-python-backend.md)).
- **Real-time control lives on the microcontroller.** No feedback loop runs
  in the browser or the backend ([ADR-0006](docs/adr/0006-real-time-control-on-microcontroller.md)).
- **One robot description feeds everything:** viewer, kinematics, simulation
  and hardware mapping ([ROBOT_DESCRIPTION.md](docs/ROBOT_DESCRIPTION.md)).
- **Simulation and hardware differ only in the joint-state source**
  (`SimulatedJoints` vs `HardwareJoints`).
- **No hardware-specific code in the frontend.** The frontend knows about
  capabilities, not about particular boards or drivers.
- **Transport, protocol and device drivers stay separate.**

## Conventions

- **Frames and units** ([ADR-0002](docs/adr/0002-frames-and-units.md)):
  right-handed, **Z-up**, metres, radians, seconds, everywhere inside the code.
  Degrees and millimetres appear only in the UI and in human-written robot
  files (as explicit `"90deg"` / `"150mm"` strings).
  Three.js Y-up is handled by a single root rotation in the viewer.
- **Python:** 3.11+, type hints, `ruff` for linting and formatting, `pytest`
  for tests. Kinematics functions are pure: no hidden global state.
- **TypeScript:** strict mode, ESLint, Vitest. Protocol and API message types
  live in one shared module.
- **Naming:** a *joint* is a robot-model concept; a *channel* is one
  actuator + feedback on a device. *Mapping* connects the two.

## Do not

- Edit anything in `legacy/`. `legacy/v4/` is the reference implementation and
  the source of regression baselines; `legacy/v5/` (start screen, serial
  discovery and device connection over aiohttp) is reference material for
  Phase 2. Copy from them; don't change them.
- Add CDN `<script>` tags. Install dependencies through npm or pip.
- Hardcode a robot type (`if robot == "scara"`) outside robot files and
  optional solver plugins.
- Send motion commands to hardware without the safety checks in
  [SAFETY.md](docs/SAFETY.md).

## Commands

Full list in [DEVELOPMENT.md](docs/DEVELOPMENT.md). Setup: `python3 -m venv .venv`,
`.venv/bin/pip install -e "backend[dev]"`, `npm --prefix frontend ci`.

```bash
.venv/bin/robotic-simulator --no-browser --reload   # backend on :8000
npm --prefix frontend run dev                       # UI on :5173, proxies /api
.venv/bin/ruff check . && .venv/bin/ruff format --check . && .venv/bin/pytest backend
npm --prefix frontend run typecheck && npm --prefix frontend run lint && npm --prefix frontend test
ROBOTIC_SIMULATOR_CMD=../.venv/bin/robotic-simulator npm --prefix frontend run test:e2e
```

The v4 golden baselines come from `python tools/make_v4_baselines.py` (runs the
frozen `legacy/v4` file). If a change alters a golden value, explain why.
