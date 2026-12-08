# 🛠️ The robot editor: build a robot in the browser

> **Status:** ✅ Phase 6. The **Robot** tab (joint table, 3D preview, Save,
> Save as, Import URDF, Export URDF) is ✅ (P6-T7), the **Diagram** tab (the
> kinematic diagram) is ✅ (P6-T8) and the **Hardware** tab (per-joint hardware
> setup, [HARDWARE_SETUP.md](HARDWARE_SETUP.md)) is ✅ (P6-T10).
> Design: [ADR-0016](adr/0016-robot-editor-ui.md) (its own page, no framework),
> [ADR-0017](adr/0017-dh-parameters-in-the-robot-description.md) (D-H rows),
> [ADR-0019](adr/0019-editor-files-and-hardware-setup.md) (where robots are saved).

The robot editor lets you make a robot **without writing a YAML file**: start
from a ready-made robot, type each joint's Denavit–Hartenberg (D-H) row, watch
the robot change in 3D as you type, and save it. Your robot then appears in
the simulator's robot list, where you can move it by dragging the IK target.

Open it from the simulator's header (**Robot editor**), or go to
<http://localhost:8000/editor.html> (with `npm run dev`:
<http://localhost:5173/editor.html>).

---

## 1. A first robot in five minutes

1. **Start from a preset.** The editor opens on **Custom arm**: three joints
   on a pedestal, each a D-H row. The **Start from** list also has every
   built-in robot (SCARA, the 6-DOF arm, …) and, once you have saved some,
   **Your robots**.
2. **Edit a D-H row.** Click a cell in the **Joints** table and type a number:
   angles in **degrees**, lengths in **millimetres**. Try J1's `a`: change
   `200` to `300`, and the 3D preview stretches the first link as you type.
   You can also type a unit yourself (`0.3m`, `1.57rad`).
3. **Add or remove joints.** **Add joint** puts a new revolute joint at the
   end of the arm, and the tool moves to it. A robot may have **up to 8**
   moving joints. Each row's 🗑 removes that joint; ↑ and ↓ swap it with its
   neighbour.
4. **Pick revolute or prismatic.** The **Type** list: *Revolute* (R) turns,
   *Prismatic* (P) slides. Changing it resets that joint's limits, since
   their unit changes (degrees ↔ millimetres).
5. **Check it moves.** Below the 3D view, each joint has a slider
   (**Manual**). **Demo** swings every joint through its range; **Home**
   puts them back.
6. **Save.** The first **Save** asks for a name, like `my_arm` (lower-case
   letters, digits and `_`, starting with a letter). After that, **Save**
   just overwrites your robot. **Save as…** saves a copy under a new name.
7. **Use it.** After saving, click **Open it in the simulator**, or pick it
   in the simulator's robot list. Drag the IK target and it follows.

> 💡 The badge at the top right says **Unsaved changes** while you have edits
> that aren't saved. If you pick another robot, import a file or leave the
> page, the editor asks before throwing them away.

## 2. What a D-H row means

Each row places a joint relative to the one before it, using the **standard
(distal) D-H convention**, the one most robotics courses teach. Starting from
the previous frame (the base for J1):

| Column | Meaning | Unit |
|---|---|---|
| **θ** (theta) | turn about **z** | degrees |
| **d** | move along **z** | mm |
| **a** | move along the new **x** | mm |
| **α** (alpha) | turn about the new **x** | degrees |

The joint itself **adds to θ** (a revolute joint) or **to d** (a prismatic
joint), so θ is the joint's angle at zero and d its slide at zero.

In the 3D preview, every D-H frame is drawn as three short arrows:
**x red**, **y green**, **z blue**. Frame {0} is the base; frame {i} is where
joint *i*'s row ends. The selected joint (click its **J1**, **J2**, … button,
or click it in 3D) is drawn in amber, and the kinematic diagram highlights it
too.

> Rows from built-in robots or URDF files may be written as an **origin**
> (x, y, z in mm, roll, pitch, yaw in degrees) and an **axis** instead of a
> D-H row. The table shows those as an *origin* row; edit them the same way.
> A row keeps its form: the editor doesn't convert between the two.

## 3. Problems, in plain words

The editor sends your robot to the backend on every edit; the backend loads
it exactly like a robot file and computes every frame (the browser does no
kinematics, [ADR-0001](adr/0001-kinematics-in-python-backend.md)).

- A cell that isn't a number turns red with a hint under it, like *Type a
  number of degrees, like 90*. Nothing changes until it reads as a number.
- A robot that doesn't load (say a lower limit above the upper one) gets a
  red box under the table listing each problem, and the cell it names is
  outlined. The 3D preview keeps the last good shape, dimmed, until it's
  fixed. A robot with problems can't be saved.
- Notes (things that load but deserve a look) are listed under **Notes**.

## 4. Files: Save, Import URDF, Export URDF

**Where your robots go.** The editor saves into your **user folder**, never
into the app's `robots/` folder:

```
~/.robotic_simulator/robots/<name>.yaml
```

(`ROBOTIC_SIMULATOR_HOME` moves it; see
[ROBOT_DESCRIPTION.md §13](ROBOT_DESCRIPTION.md#13-robots-made-in-the-robot-editor-phase-6).)
A saved robot is an ordinary robot file: open it in a text editor, copy it
into `robots/`, or share it. You can't overwrite a built-in robot: editing
`scara` and pressing **Save** asks for a new name (`scara_copy` is offered).

**Import URDF…** reads a `.urdf` file (up to 2 MB) from your computer and
opens it as a new, unsaved robot. Whatever URDF has that this format doesn't
(`<transmission>`, `<gazebo>`, `<ros2_control>`, STL meshes, …) is listed
under *things that didn't carry over*. Save it to keep it. The URDF subset is
in [ROBOT_DESCRIPTION.md §12](ROBOT_DESCRIPTION.md#12-compatibility-with-urdf-phase-6).

**Export URDF** downloads the **saved** robot as `<name>.urdf` (for ROS and
other tools), so save your changes first. D-H rows are written as origins
(URDF has no D-H), and what URDF can't say exactly is listed after the
download.

## 5. Shapes the editor draws for you

A robot made from D-H rows has no shapes of its own, so in the simulator it
would be invisible. For each **D-H joint whose link has no shapes**, the
editor adds simple ones and keeps them in step with the row: a housing on the
joint axis (a sleeve for a prismatic joint), a rod over `d` and a bar over
`a`. They are named `auto …`, use the material `editor_link`, and are drawn
only (`collide: false`), so they never count in the collision check. A link
with any shape of its own (a preset's, a URDF's, or one you wrote) keeps its
shapes and gets none of these.

The tool follows the arm too: an end effector sitting on the last D-H frame
(`origin: {xyz: [a, 0, 0], rpy: [α, 0, 0]}`) stays on it when you change
that row, add a joint after it or remove the last one.

## 6. For developers

| Part | Where | Notes |
|---|---|---|
| Page shell, tabs, shared state | `frontend/editor.html`, `src/editor/main.ts`, `src/editor/selection.ts` | P6-T1 |
| Joint table, files, guard | `src/editor/table/` | `draft.ts` (pure edits on the draft), `units.ts`, `session.ts` (unsaved changes), `files.ts`, `dialogs.ts`, `index.ts` (the view) |
| 3D preview | `src/editor/preview/` | `sync.ts` (one preview request at a time, newest wins), `skeleton.ts` (what to draw, pure), `draw.ts` (three.js), `index.ts`; reuses `viewer/scene.ts` |
| Kinematic diagram | `src/editor/diagram/` | P6-T8; draws `state.preview` (mounted with `fetchPreview: false`) |
| Styles | `src/editor/editor.css` | theme tokens only |
| Backend | `api/editor/robots.py`, `api/editor/urdf.py`, `model/catalog.py` | P6-T6 |

**Data flow.** The table owns the draft (`state.draft`, the robot file as
JSON, unit strings kept). The preview watches it and posts it to
`POST /api/editor/preview` with its slider values; the reply (link frames,
joint origins and axes, D-H frames, problems) goes into `state.preview`,
which the table (problems), the preview and the diagram all read. Only the
preview fetches, so each edit costs one request. Selecting a joint anywhere
sets `state.selection`.

**Tests.** `tests/unit/editorUnits.test.ts`, `editorDraft.test.ts`,
`editorPreview.test.ts`; `tests/e2e/editor.spec.ts` (PLAN-phase-6 Done-when
4: preset → edits → each edit drawn within 150 ms → save → IK in the main
app; Import URDF of a fixture; Export URDF download; the guard; axe).
For Playwright, the page exposes `window.__editor` (state, dirty, origin) and
`window.__editorPreview()` (what the 3D preview drew).
