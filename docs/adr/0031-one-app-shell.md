# ADR-0031: One app with four places (the Studio UI)

- **Status:** Accepted (owner, 2026-12-09)
- **Date:** 2026-12-09
- **Deciders:** project owner

## Context
After Phase 7 the frontend is two pages: the main app (`index.html`:
simulation, hardware, telemetry, tuning) and the robot editor
(`editor.html`: builder, D-H table, diagram, hardware setup; ADR-0016,
ADR-0023). They have separate top bars and a user has to know which page
holds what. The owner asked for a new design and picked the **Studio**
direction (2026-12-09): dark by default with a light theme, robot-first,
friendly hints. About 23,000 lines of TypeScript, framework-free (ADR-0004).

## Options considered
1. **Keep two pages, restyle both.** Least work; the split stays confusing.
2. **One app, four places (Build, Simulate, Hardware, Lab) in a left rail,
   framework-free, hash routes.** Reuses every feature module; only the shell,
   layout and styles are new. One top bar with STOP always visible.
3. **Rewrite in a framework (React, Svelte).** Cleanest components; days of
   rewriting working code and its tests.

## Decision
Option 2. `index.html` becomes the only app page with routes `#/build`,
`#/simulate`, `#/hardware`, `#/lab`; `editor.html` redirects to `#/build`.
The feature modules stay; they mount into the place's panels. Still no UI
framework (ADR-0004 and ADR-0016 hold; this amends ADR-0016's and
ADR-0023's "own page").

## Consequences
- One top bar (robot, Simulate/Hardware, Enable motors, STOP) and one status
  bar everywhere; the editor's draft guard covers leaving Build.
- Playwright specs that open `/editor.html` move to `/#/build`.
- The main app and the editor share one WebSocket session; the editor's REST
  calls are unchanged.
- The motor lab and calibration wizard (Phase 7 area G, built in the current app) move into Lab.

## Amendment (owner, 2026-12-09): the Workbench look
The owner picked a new look from three mockups. The decision above stands
(one app, four places, hash routes, no framework); only the shell's layout
changed: the places are tabs in the top bar instead of a left rail, the
context panel is on the left, and Simulate has an inspector on the right.
[UI_DESIGN.md](../UI_DESIGN.md) describes it.

## Revisit if
The app outgrows framework-free DOM code (ADR-0016's ~10,000-line DOM
trigger for one place), or a place needs its own window.
