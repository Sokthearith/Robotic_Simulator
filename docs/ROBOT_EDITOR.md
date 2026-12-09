# 🛠️ The robot editor: build a robot in the browser

> **Status:** ✅ Phase 6, 🟡 Phase 7. The **Builder** tab (templates, build
> list, undo/redo, stats, *Try in the simulator*) is ✅ (P7-T12, P7-T13); the
> **Robot** tab (joint table, 3D preview, Save, Save as, Import URDF with its
> STL/OBJ/GLB meshes, Export URDF) is ✅ (P6-T7, P7-T6); the **Diagram** tab
> (the kinematic diagram) is ✅ (P6-T8) and the **Hardware** tab (per-joint
> hardware setup, [HARDWARE_SETUP.md](HARDWARE_SETUP.md)) is ✅ (P6-T10).
> Design: [ADR-0016](adr/0016-robot-editor-ui.md) (its own page, no framework),
> [ADR-0023](adr/0023-robot-builder-in-the-editor.md) (the builder),
> [ADR-0017](adr/0017-dh-parameters-in-the-robot-description.md) (D-H rows),
> [ADR-0019](adr/0019-editor-files-and-hardware-setup.md) (where robots are saved).

The robot editor lets you make a robot **without writing a YAML file**: build
one from parts in the **Builder**, or type each joint's Denavit–Hartenberg
(D-H) row in the **Robot** tab, watch the robot change in 3D, and save it. Your robot then appears in
the simulator's robot list, where you can move it by dragging the IK target.

Open the **Build** tab in the app's top bar, or go to
<http://localhost:8000/#/build> (with `npm run dev`:
<http://localhost:5173/#/build>). Old `/editor.html` links still work: they
redirect there.

---

## 0. The Builder: a robot from parts

The editor opens on the **Builder** tab.

1. **Pick a template.** Eight cards: 6-DOF arm, SCARA, custom arm, Cartesian,
   cylindrical, polar, desktop 3-axis and pan-tilt. Each is a working robot
   with parts, collision shapes and a tool.
2. **Shape the build list.** It reads from the **Base**, through each joint
   (J1, J2, … and F for a fixed one), to the **Tool**. Click a **+** between
   two slots to insert a joint or a group (a 2- or 3-axis wrist, a lift, a
   gantry). Each joint has ↑ ↓ (reorder), ⧉ (duplicate) and 🗑 (delete). At
   most 8 moving joints and 12 in all.
3. **Set a joint.** Click it: its label, its type (revolute, continuous,
   prismatic, fixed), its D-H row as sliders (θ and α snap to 0, 90, −90,
   180°) and its limits.
4. **Pick a tool, a base and a mount.** Click **Tool**: a flange, a gripper
   (its second finger follows the first), a vacuum cup, a torch, a pen, …,
   and its length to the tool point. Click **Base**: a pedestal, a plate, a
   riser or none, mounted on the floor, a wall or the ceiling, at a height.
5. **Undo and redo** with the buttons or **Ctrl+Z** / **Ctrl+Y** (100 steps).
6. **Watch the stats.** Degrees of freedom, reach, horizontal reach and
   vertical range, with ▲ or ▼ after each change. **Design checks** warn
   about a tool point that reaches below the floor, or a last joint with
   nothing after it.
7. **Try it.** **Try in the simulator** opens the simulator with your robot
   as a *draft* (`<name>.draft`, overwritten by the next try). **Save** keeps
   it as one of your robots. **Import v7.4…** opens a `.dclab-robot.json`
   file from the old Robot Builder (paint and lead-screw leads don't carry
   over; it says so).

The Robot, Diagram and Hardware tabs follow every change. **Edit it as a D-H
table** opens the Robot tab. Parts, stats and frames all come from the
backend. A robot not made in the Builder (a built-in one, a URDF) opens in
the Robot tab; the Builder asks you to pick a template.

## 1. A first robot in five minutes (the Robot tab)

1. **Start from a preset.** The **Robot** tab opens on **Custom arm**: three joints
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
opens it as a new, unsaved robot. Pick the URDF **and its mesh files**
together (STL, OBJ or GLB, up to 5 MB each): they are converted to GLB in
your user folder (`robots/meshes/<name>/`), and a mesh link without collision
shapes gets a fitted capsule. Whatever URDF has that this format doesn't
(`<transmission>`, `<gazebo>`, `<ros2_control>`, DAE meshes, …) is listed
under *things that didn't carry over*. Save it to keep it. The URDF subset is
in [ROBOT_DESCRIPTION.md §12](ROBOT_DESCRIPTION.md#12-compatibility-with-urdf-phase-6).

Deleting one of your robots also deletes its `robots/meshes/<name>/` folder.

### Import a STEP assembly (your own CAD)

**Import STEP…** (✅, [ADR-0032](adr/0032-step-import-in-the-browser.md), ADR
status *Proposed*) draws the robot from your CAD instead of the generated
shapes: export your assembly from SOLIDWORKS, Fusion, Onshape or FreeCAD as
a `.step` / `.stp` file (up to 50 MB) and pick it.

1. **Model the robot in its zero pose** (every joint at 0, as the robot file
   defines it), with the CAD origin at the robot's base.
2. The file is read in your browser (the first time, a 7 MB reader loads).
   A dialog lists the CAD parts by their assembly names (`Arm / Link_2 /
   Bracket`). Each part gets a **link**, guessed from its name (`Base`,
   `link_2`, `Upper_Link-1`, `J3` = the third joint's link); change any that
   are wrong, or pick **Leave out** (screws, for example).
3. **CAD frame:** the units (the file's own unit is chosen: millimetres,
   metres or inches), which axis is up (Z for most CAD tools; Y for some),
   and a move in mm if the CAD origin isn't the robot's base.
   **Keep the generated shapes too** keeps the link's old shapes beside the CAD.
4. **Apply.** A built-in or new robot is first saved as your own copy (you
   pick the name). The backend puts each part in its link's frame, writes one
   GLB per link and colour under `robots/meshes/<name>/cad_*.glb`, replaces the
   link's shapes with `mesh` shapes, and gives a link with no collision shape a
   fitted capsule. The robot is saved: open it in the simulator and the parts
   move with their joints. Importing again replaces the earlier CAD.

The STEP file's colours are kept (one per part); textures are not. Problems
are said plainly: not a STEP file, too big, nothing assigned, more than
600 000 triangles (leave out small parts or export a coarser mesh).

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
| Mount in the Build place, tabs, shared state | `src/editor/mount.ts`, `src/editor/selection.ts` (`frontend/editor.html` only redirects to `/#/build`) | P6-T1, Phase 8 |
| Builder | `src/editor/builder/` | P7-T13: `model.ts` (pure edits on the draft, `History`), `views.ts` (build list, panels), `stats.ts`, `sync.ts` (newest request wins), `shell.ts` (the view; opens and saves through the table's `TableApi`) |
| Joint table, files, guard | `src/editor/table/` | `draft.ts` (pure edits on the draft), `units.ts`, `session.ts` (unsaved changes), `files.ts`, `dialogs.ts`, `index.ts` (the view) |
| 3D preview | `src/editor/preview/` | `sync.ts` (one preview request at a time, newest wins), `skeleton.ts` (what to draw, pure), `parts.ts` (the `part` and `mesh` visuals, posed by the backend's frames, pure), `draw.ts` (three.js: detailed parts from `viewer/cad/`, the saved GLBs from `meshCache`), `index.ts`; reuses `viewer/scene.ts` |
| Kinematic diagram | `src/editor/diagram/` | P6-T8; draws `state.preview` (mounted with `fetchPreview: false`) |
| Styles | `src/editor/editor.css` | theme tokens only |
| Backend | `api/editor/robots.py`, `api/editor/urdf.py`, `model/catalog.py` | P6-T6 |
| STEP import | `src/editor/cad/` (`model.ts` parts, name guesses, request: pure; `read.ts` + `step.worker.ts` + `occt.ts` read with `occt-import-js`, lazy, in a worker; `dialog.ts`; `index.ts` the flow), `model/cad_attach.py`, `api/editor/cad.py` | ADR-0032: `POST /api/editor/robots/{name}/cad`; fixture `frontend/tests/fixtures/step/two_link_arm.step` (`tools/make_step_fixture.py`) |
| Builder backend | `model/builder/` (`catalog.py` templates and modules, `generate.py` parts and capsules, `v74.py`), `api/editor/{builder,drafts,stats}.py` | P7-T12: `GET /api/editor/builder/catalog`, `POST …/builder/parts`, `POST …/builder/import-v74`, `PUT /api/editor/drafts/{name}`, `POST /api/editor/stats` |

**Builder data flow.** A builder draft is a robot file with a `builder:`
block. Each change edits the arm (the joints the builder didn't generate) in
the browser, then `POST /api/editor/builder/parts` rewrites the chain, the
tool and fingers, the `part` visuals and the `capsule` collisions, and the
reply becomes `state.draft`. Stats come from `POST /api/editor/stats`
(`kinematics/reach.py`, 700 poses), 250 ms after the last change. The 3D
preview card moves into the Builder tab while it is shown and draws the
`part` shapes (`preview/parts.ts`).

**Data flow.** The table owns the draft (`state.draft`, the robot file as
JSON, unit strings kept). The preview watches it and posts it to
`POST /api/editor/preview` with its slider values; the reply (link frames,
joint origins and axes, D-H frames, problems) goes into `state.preview`,
which the table (problems), the preview and the diagram all read. Only the
preview fetches, so each edit costs one request. Selecting a joint anywhere
sets `state.selection`.

**Tests.** `tests/unit/editorUnits.test.ts`, `editorDraft.test.ts`,
`editorPreview.test.ts`; `tests/e2e/editor.spec.ts` (Phase 6 Done-when
4: preset → edits → each edit drawn within 150 ms → save → IK in the main
app; Import URDF of a fixture; Export URDF download; the guard; axe).
The builder: `tests/unit/builderModel.test.ts`, `builderViews.test.ts`,
`tests/e2e/builder.spec.ts`; backend `test_builder.py` (v7.4 tool points to
1e-6 m), `test_builder_robots.py`, `test_builder_api.py`.
For Playwright, the page exposes `window.__editor` (state, dirty, origin),
`window.__editorPreview()` (what the 3D preview drew) and `window.__builder`
(idle, undo steps, stats, warnings).
