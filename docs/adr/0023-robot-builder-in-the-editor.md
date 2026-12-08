# ADR-0023: The robot builder is the editor's start view

- **Status:** Accepted by delegation (coordinator, 2026-12-08); the owner may overrule
- **Date:** 2026-12-08
- **Deciders:** coordinator, by the owner's delegation for Phase 7
- **Amends:** [ADR-0016](0016-robot-editor-ui.md)

## Context
v7.4's Robot Builder customises a robot "like a game loadout": templates,
a build list of parts and modules, end effectors, base and mount, styles,
paint, stat bars, undo/redo, and every change applied live to the
simulator and hardware pages. ADR-0016 put the editor on its own page,
framework-free, sharing state with the main app only through saved files;
its revisit trigger is "the editor passes ~4,000 lines of DOM code, or a
second large form-heavy tool appears". The editor is already about 5,200
lines of TypeScript (pure model code included), and the builder is that
second tool.

## Options considered
1. **A separate builder page**, beside the editor. Con: two pages editing
   the same robot file, two save paths.
2. **The builder is the editor's start view** (`editor.html`): the build
   list, customise panels and stat bars come first; the D-H table, diagram
   and hardware tabs stay, on the same draft. Changes reach the main app
   when saved, plus a **Try in the simulator** button that saves a draft
   and opens it in the main app.
3. **Live sync** into the main app (v7.4). Con: the main app's robot would
   be an unsaved draft while a session or a device is live; mixes edit
   state with hardware state.
4. **Adopt a UI framework now.** Con: two ways to build UI, a new
   dependency, and the editor's existing modules rewritten or mixed.

## Decision
Option 2, framework-free. The builder lives in `frontend/src/editor/builder/`,
split into modules (shell and build list, part catalog view, customise
panels, stat bars, history), none over ~800 lines. The draft is still an
immutable robot-file JSON (`table/draft.ts`), so undo/redo is a stack of
drafts. **Try in the simulator** saves the draft to the user folder as
`<name>.draft` (`PUT /api/editor/drafts/{name}`, a reserved suffix that
the robot list marks as a draft) and opens `/?robot=<name>.draft`.

**What the builder writes** (all in [`robot-description/0.2`](0024-robot-mounts.md)):
- `part` visual shapes, `{shape: part, kind, params}`, drawn procedurally by
  the viewer (housing, flange, plate, tube, T-slot beam, rail, carriage,
  telescopic, quill, pedestal, plate base, riser, U-yoke, tool bodies),
  placed in link frames (no FK in the browser, [ADR-0001](0001-kinematics-in-python-backend.md));
- `capsule` collisions fitted to each part ([ADR-0021](0021-mesh-formats-and-collision-capsules.md));
- an end effector `tool: {type, length, grip?}` (the TCP comes from `length`;
  a gripper adds mimic finger joints, [ADR-0022](0022-mimic-joints.md));
- a `builder:` block (template, part list, styles, paint scheme) so the
  build list reopens as built. The robot file stays the one source: the
  generated shapes are written out, and a file edited by hand without the
  block still loads.

The geometry of parts is generated in Python (`model/builder/`); the
editor asks the backend for a draft's parts and stats, as it does for
frames.

## Consequences
- One page, one draft, one save path; the main app never shows an unsaved robot it didn't ask for.
- The editor grows; the module size budget keeps files reviewable.
- v7.4 builder JSON (mm/deg) can be imported through a converter (P7-T12).

## Revisit if
The editor passes ~10,000 lines of DOM code, or reviews keep finding
re-render and focus bugs a framework would remove.
