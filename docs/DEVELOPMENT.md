# 🛠️ Development Guide

How to set up, build, test and contribute. For the *why*, see
[ARCHITECTURE.md](ARCHITECTURE.md).

> Everything below the "Today" section is 📋 **planned**. It becomes true
> when Phase 1.5 Step 1 lands. Update this file in that same pull request.

## Today

Only the frozen prototype runs:

```bash
python3 legacy/v4/robot_visualizer_4.py --no-browser --port 8000
```

Self-test with a JSON report:

```bash
python3 legacy/v4/robot_visualizer_4.py --report /tmp/v4_selftest.json
```

Then open `http://localhost:8000/?selftest=1`.

---

## Prerequisites (📋 from Step 1)

| Tool | Version | Who needs it |
|---|---|---|
| Python | ≥ 3.11 | Everyone |
| Node.js + npm | ≥ 20 LTS | Frontend contributors only |
| PlatformIO | latest | Firmware contributors (Phase 3) |
| git | any recent | Everyone |

## Setup

```bash
python3 -m venv .venv && source .venv/bin/activate
```

```bash
pip install -e "backend[dev]"
```

```bash
npm --prefix frontend install
```

## Run in development (two terminals)

```bash
robotic-simulator --no-browser --reload
```

```bash
npm --prefix frontend run dev
```

Open http://localhost:5173. Vite forwards `/api` and `/ws` to the backend on
:8000 and reloads instantly on save.

## Test

| What | Command |
|---|---|
| Python lint and format | `ruff check backend && ruff format --check backend` |
| Python tests | `pytest backend` |
| TypeScript types | `npm --prefix frontend run typecheck` |
| Frontend unit tests | `npm --prefix frontend test` |
| Browser self-test (Playwright) | `npm --prefix frontend run test:e2e` |

### Test layers

```mermaid
flowchart TB
    U["Unit tests<br/>math, unit parsing, codec, mapping"] --> G["Golden / regression<br/>FK and IK vs v4 baselines"]
    G --> C["Contract tests<br/>WebSocket messages: pydantic ↔ TypeScript"]
    C --> E["End-to-end<br/>Playwright self-test in a real browser"]
    E --> H["Hardware-in-the-loop<br/>FakeDevice first, then the real ESP32 (Phase 3)"]
```

- **The v4 baselines are sacred.** If a change alters a golden value,
  explain why in the pull request.
- **No hardware needed for CI:** `FakeDevice` implements the full device
  protocol in Python.

## Build a release

```bash
npm --prefix frontend run build
```

```bash
python -m build backend
```

The frontend build is copied into `backend/src/robotic_simulator/web/`, so
users only need `pip install` and never Node.

## Conventions

- **Units:** SI inside code and on every wire. Degrees and mm only in the UI
  and in robot files as `"90deg"` strings ([ADR-0002](adr/0002-frames-and-units.md)).
- **Frames:** Z-up. The viewer's root group is the only place that converts to Three.js Y-up.
- **Python:** type hints everywhere; kinematics functions are pure; dataclasses or pydantic models for data.
- **TypeScript:** `strict: true`; no `any` in `api/messages.ts`.
- **Naming:** joint (robot concept) vs channel (device concept); the mapping connects them.
- **Docs:** every interface change updates its doc in the same pull request. Big decisions get an [ADR](adr/0000-template.md).

## Git workflow

- `main` stays runnable. Work happens on branches: `feat/…`, `fix/…`, `docs/…`, `refactor/…`.
- One plan step per pull request. The PR description says which step, and how it was tested.
- Commit messages are imperative ("Add YAML robot loader"), with a body that explains *why*.
- CI must pass before merging.
