# ADR-0004: Frontend uses Vite + TypeScript, with Three.js from npm

- **Status:** Accepted
- **Date:** 2026-12-06
- **Deciders:** project owner

## Context
The v4 frontend is about 1,200 lines of JavaScript embedded in a Python
string. It loads Three.js r128 (2021), Tailwind's CDN build and
`lucide@latest` from CDNs, so it breaks offline and versions can drift. The
frontend will grow: robot editor, hardware panel, telemetry graphs, PID tools.
Its WebSocket messages must match the backend exactly.

## Options considered
1. **Plain ES modules, vendored libraries, no build step.** Nothing to
   install; edit and refresh. Gets messy as the UI grows, with no type
   checking of messages.
2. **Vite + TypeScript.** Typed messages, fast dev server, scales well.
   Contributors need Node.js.
3. **A framework (React, Svelte, Vue) on top of Vite + TS.** Helps with large
   form-heavy UIs, but adds a learning curve now.

## Decision
Option 2, chosen by the project owner. Framework: none for now, to keep the
v4 UI port direct. A UI framework can be adopted with a later ADR when the
robot editor or hardware panels start.

## Consequences
- **Dependencies are pinned in `package-lock.json`:** `three` (current
  release), `three/addons/controls/OrbitControls.js`, `tailwindcss` v4 with
  `@tailwindcss/vite`, and `lucide`.
- **Development:** `npm run dev` (Vite on :5173) proxies `/api` and `/ws` to
  the backend on :8000.
- **Release:** `npm run build` → `frontend/dist/`, copied into the Python
  package's `web/` folder. **End users never need Node.**
- **Message types** live in `frontend/src/api/messages.ts`. They must match
  [WEBSOCKET_API.md](../WEBSOCKET_API.md); generating them from the backend's
  pydantic schemas is a later improvement.
- **Upgrading from Three.js r128** changes lighting and colour management
  (physically based light units, sRGB output). Lights and materials need
  re-tuning. Geometry and joint transforms aren't affected.

## Revisit if
The UI becomes form-heavy enough that hand-written DOM code slows work down.
