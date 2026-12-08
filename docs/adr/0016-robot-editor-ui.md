# ADR-0016: The robot editor stays framework-free, on its own page

- **Status:** Accepted by delegation (owner, 2026-12-08); the owner may overrule
- **Date:** 2026-12-08
- **Amended by:** [ADR-0023](0023-robot-builder-in-the-editor.md) (2026-12-08): the robot builder is the editor's start view; *Try in the simulator* saves a draft
- **Deciders:** window 1 (coordinator), by the owner's delegation for Phases 5–6
- **Settles:** ROADMAP open decision #5

## Context
Phase 6 adds a robot editor: a joint table (revolute or prismatic, D-H rows
or origins, limits), presets (6-DOF arm, SCARA, custom), a live 3D preview,
a kinematic diagram and a per-joint hardware setup. The app is plain
TypeScript with small DOM helpers (`ui/dom.ts`, `h(...)`), Three.js and Vite
([ADR-0004](0004-frontend-vite-typescript.md)); the connect wizard
(~2,500 lines) is built the same way. ROADMAP open decision #5 asks whether
the editor justifies a UI framework.

## Options considered
1. **A framework (Preact, Svelte, Lit) for the editor only.**
   - Pro: declarative forms with many fields; less code for re-rendering.
   - Con: two ways to build UI in one app; a new dependency and build
     plugin; contributors learn both; the wizard's lessons (no rebuild on
     telemetry, focus kept) would be relearned in a new model.
2. **Framework-free, like the rest of the app**, with the editor on its own
   page (`editor.html`, a second Vite entry) that reuses the viewer modules.
   - Pro: one way to build UI; no new dependency; a separate page keeps the
     main app's startup and bundle unchanged and lets Phase 6 work without
     touching the main shell (Phase 5 works there at the same time).
   - Con: more hand-written DOM code for forms; the editor and the main app
     share state only through the backend (saved files).
3. **Framework-free, inside the main page** as another panel.
   - Pro: no page switch.
   - Con: the main page is shared with Phase 5's dock and panels at the same
     time; the editor's state (an unsaved draft robot) would mix with the
     live session's robot.

## Decision
Option 2. The editor is `frontend/editor.html` + `src/editor/`, plain
TypeScript with the app's DOM helpers and design tokens, reusing
`viewer/` for the 3D preview. It talks to the backend over REST (`/api/editor/…`)
and, for the hardware setup, the existing WebSocket messages. The main
app's header links to it; a saved robot appears in the main app's robot list.

## Consequences
- No new frontend dependency in Phase 6.
- Revisit the framework question only if the editor's form code gets hard to
  maintain (see below).

## Revisit if
The editor passes ~4,000 lines of DOM code, or a second large form-heavy
tool appears.
