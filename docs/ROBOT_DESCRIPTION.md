# Robot Description Format, `robot-description/0.1` and `0.2`

> Status: ✅ **implemented** (Phase 1.5 Step 2): files load, are checked, and are
> served by `GET /api/robots/{name}`. ✅ The viewer draws robots from the
> served model (Step 3, `frontend/src/viewer/buildRobot.ts`), and its
> interference highlight follows the `collision` block (§8). ✅ FK and IK are
> generic over the loaded model (Phase 1.5), and the backend collision check
> (`collision/`, Phase 2) uses the `collision` block (§8). Decision record:
> [ADR-0003](adr/0003-robot-description-format.md).
>
> **Editor support:** the JSON Schema is
> [`docs/schema/robot-description-0.1.json`](schema/robot-description-0.1.json).
> In VS Code with the YAML extension, add
> `# yaml-language-server: $schema=../docs/schema/robot-description-0.1.json`
> as the first line of a robot file to get autocompletion and inline checks.
>
>
> **Phase 6:** ✅ joints described by a
> D-H row (§4a, P6-T2), ✅ GLB mesh visuals (§3: loaded since P6-T2, drawn
> since P6-T5), ✅ robots made in the [robot editor](ROBOT_EDITOR.md) (§13,
> P6-T6 and P6-T7) and ✅ URDF import and export (§12, P6-T3 and P6-T4).
>
> **Phase 7: `robot-description/0.2`** (§14, P7-T5 to P7-T7): ✅ floor, wall
> and ceiling `mount`, ✅ `mimic` joints, ✅ the `capsule` shape (visual and
> collision), ✅ `part` shapes (drawn as a simple primitive per kind for now),
> ✅ an end effector's `tool` and ✅ the `builder` block (kept as data); ✅ URDF
> import of `<mimic>`, a `world` mount joint and STL/OBJ meshes (converted to
> GLB). A 0.1 file loads and is served exactly as before. Schema:
> [`docs/schema/robot-description-0.2.json`](schema/robot-description-0.2.json).
>
> **Examples:** [`robots/two_link_arm.yaml`](../robots/two_link_arm.yaml) (start
> here), [`robots/scara.yaml`](../robots/scara.yaml),
> [`robots/articulated.yaml`](../robots/articulated.yaml).

One file describes one robot. The backend loads it, validates it, converts
units to SI and serves it as JSON. The viewer, kinematics, simulator and
hardware layer all use the same loaded model.

## 1. Conventions

- **Frames:** right-handed, **Z-up** ([ADR-0002](adr/0002-frames-and-units.md)).
- **Units:** bare numbers are SI: metres, radians, m/s, rad/s. Strings with a
  unit suffix are converted on load: `"90deg"`, `"150mm"`, `"30cm"`,
  `"1.2rad"`, `"180deg/s"`. Use whichever is clearer.
- **Origins:** a joint's `origin` is the pose of the joint frame relative to
  the **parent link frame**. `xyz` is in metres; `rpy` is roll-pitch-yaw
  about fixed X, Y, Z, as in URDF.
- **Child link frame:** this equals the joint frame after the joint moves, as
  in URDF.
- **Names:** `snake_case` and unique within their section (links, joints,
  end effectors). The robot `name` must equal the file name without `.yaml`.

## 2. Top-level structure

```yaml
schema: robot-description/0.1   # required: 0.1, or 0.2 to use the §14 fields
name: two_link_arm              # required, unique id (also the file name)
title: "Two-Link Planar Arm"    # optional display name
description: "Beginner example" # optional
base_link: base                 # required: root of the tree

materials:   { <name>: {color: "#rrggbb", metalness: 0..1, roughness: 0..1} }
links:       [ <link> ... ]          # required
joints:      [ <joint> ... ]         # required (may be empty for a static model)
end_effectors: [ <end_effector> ... ] # required: at least one for IK
ik:          <ik block>              # optional
collision:   <collision block>       # optional
display:     <display block>         # optional UI hints (§8a)
home:        { <joint_name>: <value> }  # optional; default 0 (or nearest in-limit value)
mount:       {type: floor|wall|ceiling, height: <m>}  # 0.2, optional; the floor (§14a)
builder:     { ... }                 # 0.2, optional: the robot builder's record (§14f)
```

## 3. Links

```yaml
- name: link1
  visuals:                        # optional list of primitives
    - name: "upper arm plate"     # optional label, shown in the UI and in collision reports
      shape: box                  # box | cylinder | sphere | hull | mesh (0.2: | capsule | part)
      size: [0.35, 0.08, 0.08]    # box: x y z
      origin: {xyz: [0.175, 0, 0], rpy: [0, 0, 0]}
      material: arm
      collide: true               # default true: also used as collision geometry
  collisions: []                  # optional extra or replacement shapes (same format)
  inertial: {mass: 1.2, com: [0.17, 0, 0]}   # optional, for dynamics later
```

### Shapes

| `shape` | Fields | Notes |
|---|---|---|
| `box` | `size: [x, y, z]` | Centred on its origin |
| `cylinder` | `radius`, `length` (or `radius_top`, `radius_bottom`); optional `radius_inner`, `segments` | Axis along local **Z**, centred on its origin (unlike Three.js, which uses Y; the viewer converts). `radius_top` is at +Z. `radius_inner` makes a hollow tube. `segments` is a viewer hint only (e.g. 6 for a hex bolt) |
| `sphere` | `radius` | |
| `hull` | `r1`, `r2`, `length`, `thickness`; optional `holes: [{center: [x, y], radius}]` | 2D convex hull of a circle r1 at the origin and a circle r2 at +X·length, extruded along Z (centred). The rounded link-plate shape from v4. Holes go straight through |
| `mesh` | `uri: meshes/x.glb`; optional `scale: [x, y, z]` (default 1) | ✅ Phase 6: loaded (P6-T2) and drawn (P6-T5) ([ADR-0018](adr/0018-glb-meshes-and-urdf.md)). Visual only. See below |
| `capsule` | `radius`, `length` | ✅ 0.2 (§14c): a cylinder with hemispherical ends, axis along local **Z**, `length` between the two hemisphere centres. Visual and collision |
| `part` | `kind`, `params`, optional `finish` | ✅ 0.2 (§14d): a procedural CAD part, drawn only |

**Meshes (✅ Phase 6).** A `mesh` is a binary glTF file (`.glb`, the only
format the robot file names; the URDF import converts STL and OBJ to GLB for
you, §12; convert DAE with e.g. Blender first). Its `uri` is relative to
the robot file and starts with `meshes/`, the folder next to it: no `..`, no
absolute path, no URL. `scale` is one factor or one per axis (a file in
millimetres: `0.001`). glTF is Y-up; the viewer turns it into our Z-up frame
once, at load, then applies `scale` and the shape's `origin`. A mesh is
**visual only**: it is never used as collision geometry (`collide: true` and
a mesh under `collisions` are refused), so give the link collision primitives
in `collisions` (a box or a cylinder around it is enough). A link whose only shapes are meshes is left out of the
collision check, and the loader warns. While a mesh loads, or if it fails to,
the viewer draws the link's collision primitives instead.
The editor's **Import STEP…** (ADR-0032, [ROBOT_EDITOR.md](ROBOT_EDITOR.md))
writes ordinary `mesh` shapes too: `meshes/<robot>/cad_<link>_<hash>.glb`,
already in the link frame (no `origin`, no `scale`), plus a `capsule` named
`CAD bounding capsule` under `collisions` for a link with no collision shape.

```yaml
- name: upper_arm
  visuals:
    - shape: mesh
      uri: meshes/upper_arm.glb   # robots/meshes/upper_arm.glb
      scale: [0.001, 0.001, 0.001]  # the file is in millimetres
  collisions:
    - shape: box
      size: ["300mm", "80mm", "80mm"]
      origin: {xyz: ["150mm", 0, 0]}
```

Bare numbers are metres. Any length may also be written as a string, e.g.
`length: "300mm"`, and any `rpy` angle as e.g. `"90deg"`.

## 4. Joints

```yaml
- name: shoulder
  type: revolute            # revolute | continuous | prismatic | fixed
  parent: base
  child: link1
  origin: {xyz: [0, 0, 0.10], rpy: [0, 0, 0]}
  axis: [0, 0, 1]           # unit vector in the joint frame
  limits:
    lower: "-135deg"        # required for revolute and prismatic
    upper: "135deg"
    velocity: "180deg/s"    # optional; used by simulation and hardware safety
    acceleration: "720deg/s^2"  # optional
  display:                  # optional UI hints only
    label: "Q1 Shoulder"
    unit: deg               # deg | rad | mm | m
  hardware: null            # see §7; null means simulation only
```

- **`continuous`:** revolute with no limits (wheels, endless tool roll).
- **`fixed`:** rigidly attaches a link, e.g. a tool flange. It has no joint value.
- **Mimic joints** (e.g. gripper fingers): ✅ 0.2, as
  `mimic: {joint: finger_left, multiplier: -1, offset: 0}` (§14b).
- **Joint vector order:** the order of non-fixed joints in the file. This is
  the order used everywhere: API, sliders and hardware.

### 4a. Joints from a D-H row (✅ Phase 6)

Instead of `origin` and `axis`, a joint may give its **Denavit–Hartenberg**
row ([ADR-0017](adr/0017-dh-parameters-in-the-robot-description.md)), the way
robotics courses and the owner's v6 prototype describe an arm. The **standard
(distal)** convention is used: from frame *i−1*, turn θ about z, move d along
z, move a along the new x, turn α about the new x.

```yaml
- name: shoulder
  type: revolute
  parent: base
  child: link1
  dh: {theta: 0, d: "100mm", a: "300mm", alpha: "90deg"}
  limits: {lower: "-135deg", upper: "135deg"}
```

- `theta`, `d`, `a`, `alpha` are all required; units as everywhere (bare
  numbers are metres and radians; `"90deg"`, `"150mm"` strings allowed).
- The joint variable **adds** to `theta` (revolute, continuous) or to `d`
  (prismatic). So `theta` is the joint's angle at q = 0.
- A joint has `origin` + `axis` **or** `dh`, never both. D-H rows and origin
  joints may be mixed in one chain: each D-H row starts from the previous
  joint's D-H frame (the base frame for the first one).
- `convention: modified` (Craig) is refused: only the standard convention is
  supported.
- The loader turns each row into an `origin` and `axis`, so FK, IK,
  collision, the viewer and URDF export work as before. `GET /api/robots/{name}`
  serves the joint with both its `origin` and its `dh` row (§10); joints
  without a row are served as before, without `dh`.
- **Where the child link's frame is.** The joint's origin is the row's θ and
  d (`Rz(θ)·Tz(d)`, after the previous row's a and α), and its axis is z. So
  the child link's frame sits on the joint axis, turned by θ + q, with x
  pointing along `a`: draw the link from 0 to `a` along x. The link's shapes,
  its end effectors and any `origin` joint on it are relative to this frame.
  The textbook frame *i* is this frame moved by `a` along x and turned by α
  about x; the next D-H row starts there. So if the last row has `a` or α,
  give the end effector `origin: {xyz: [a, 0, 0], rpy: [α, 0, 0]}` to put the
  tool on frame *n*.

**Tree rule:** every link except `base_link` is the `child` of exactly one
joint. Branches are allowed, so a link may be the parent of several joints.
Closed loops are not allowed (as in URDF).

## 5. End effectors

```yaml
end_effectors:
  - name: tool
    parent: link2
    origin: {xyz: [0.30, 0, 0], rpy: [0, 0, 0]}   # the TCP frame
```

Several are allowed: dual-arm robots, or a gripper plus a camera. IK requests
name the end effector they target.

## 6. IK block

```yaml
ik:
  solver: dls               # default; generic damped least squares
  # solver: scara_analytic  # optional plugin; it validates the structure it expects
  orientation: none         # none | tool_down | full
  options:
    max_iterations: 80
    damping: 0.02
    position_tolerance: "0.05mm"
  workspace:                # optional constraints projected before solving
    keepout_cylinders:
      - {center: [0, 0], radius: 0.24, z_max: 0.18}
    floor_clearance: 0.02
```

v4's 6-DOF behaviour (tool pointing down, pedestal keep-out, floor clearance)
maps to `orientation: tool_down` plus `workspace`. v4's analytical SCARA maps
to `solver: scara_analytic`.

✅ Implemented in Phase 1.5 Step 4 (`backend/src/robotic_simulator/kinematics/`:
`ik.py`, `ik_dls.py`, `workspace.py`, `plugins/`).

**How a request is solved.** Every solver goes through the same steps:

1. **Workspace projection** (`workspace`, optional). A target inside a keep-out
   cylinder (a vertical cylinder from the floor up to `z_max`) is pushed out
   radially to its surface at the same height. A target exactly on the axis is
   pushed along +X. Then a target below `floor_clearance` is raised to it.
   These are rules about where the tool may go. They are not reach limits.
2. **The solver** named by `solver`, starting from the current joint vector.
3. **The check:** the answer is clamped to the joint limits and measured with
   the generic FK.

**`orientation`**

| Value | Meaning |
|---|---|
| `none` | Only the end-effector position counts. |
| `tool_down` | The end effector's local **+Z axis** (its approach direction) should point straight down (world −Z). This is best effort: if the tool can't point down at that spot, the position is still reached and the tool tilts. |
| `full` | Position and orientation both count. The request gives `rpy`; without it, the current orientation is held. |

So for `tool_down`, give the end-effector frame a +Z axis that points out of
the tool, as `articulated.yaml` does.

**`options`:** `max_iterations` is the number of steps per attempt (`dls`).
`damping` is the λ of damped least squares. `position_tolerance` (default
0.05 mm) is how close counts as reached.

**Solvers**

| `solver` | Works for | Notes |
|---|---|---|
| `dls` (default) | Any arm: revolute, continuous and prismatic joints, any number | v4's 6-DOF solver generalised. It tries the current pose first, then the home pose turned towards the target. If neither reaches the target, it tries up to 16 fixed restart poses, which gets it out of the wrong elbow branch or off a joint stop. A joint resting on a limit is locked while the others finish the move. |
| `scara_analytic` | SCARA arms: shoulder yaw, elbow yaw, Z stroke and tool roll, in that order, all with vertical axes, with the end effector on the roll axis | The v4 closed-form solver: exact and about 10× faster. Lengths and offsets are read from the file. Targets are kept 1 mm inside the full-stretch and folded reach, as in v4, and the tool roll holds the tool's yaw. A robot that doesn't fit gets an error explaining which joint is wrong. |

**The result** (`IKResult`): `q`, `requested` (as asked), `target` (where the
solver aimed: after the workspace projection, and moved onto the reachable set
if out of reach), `clamped` (`target` ≠ `requested`), `error_m` (end effector
to `target`), `tilt_rad` (orientation error, 0 for `none`), `ok`, `iterations`,
`ms` and `solver`. `ok` is true when the end effector reached the requested
point, allowing for the workspace projection, within `position_tolerance`.
An out-of-reach request gives `ok: false`, with the closest pose found in `q`
and the point it reaches in `target`.

New solvers are plugins: see `kinematics/plugins/__init__.py`.

## 7. Hardware mapping (✅ used for motion since Phase 3)

```yaml
  hardware:
    device: arm_controller      # name of a device in the hardware profile
    channel: 0                  # actuator channel on that device
    gear_ratio: 5.18            # actuator turns per joint turn (or m per m)
    direction: 1                # 1 or -1
    zero_offset: "12.5deg"      # joint = (actuator / gear_ratio) * direction - zero_offset
```

Conversion between joint units and actuator units happens only in the backend
`hardware.mapping` module. Firmware works in actuator units and never sees
robot geometry. Encoder and motor *types* are configured per device channel
in a separate **hardware profile** file, not in the robot file, so the same
robot can run on different hardware. A profile can also override these
defaults ([HARDWARE_ABSTRACTION.md §5](HARDWARE_ABSTRACTION.md#5-hardware-profile-separate-from-the-robot-file);
examples in `profiles/`). The conversion is `hardware/mapping.py`.

## 8. Collision block

```yaml
collision:
  ignore_adjacent: true       # default: skip pairs of links joined directly by a joint
  ignore_pairs:               # in addition to the defaults
    - [base, link2]           # e.g. a base that can never reach link 2
  floor: true                 # check against the z = 0 plane
  sweep:                      # optional: joint values the self-test's interference sweep tries
    q1: ["-90deg", 0, "90deg"]  # a list of values (units allowed, within the limits)
    q2: {steps: 9}              # or evenly spaced values from lower to upper, ends included
```

**Sweep:** the browser self-test (`/?selftest=1`) poses the robot at every
combination of these values and counts interferences. Joints not listed get
5 steps (a continuous joint: 5 values over one turn). The served model always
has `collision.sweep` as one SI list per moving joint, in `joint_order`. The
v4 robots list v4's own grids, so their counts match the v4 report.

**Defaults:** shapes within the same link are never checked against each
other. Pairs of links connected directly by a joint are skipped too, unless
`ignore_adjacent: false`. v4 checked *every* pair of different links,
adjacent ones included, so the two converted v4 robots set
`ignore_adjacent: false` to keep its results.

## 8a. Display block

UI hints only; kinematics never reads them.

```yaml
display:
  target_range: {x: [-0.6, 0.6], y: [-0.6, 0.6], z: [0.10, 0.20]}   # IK target slider ranges
  default_target: [0.35, 0.20, 0.15]                                # where the target starts
  paths:                                                            # demo paths for the target (all optional)
    lissajous: {center: [0, -0.38, 0.17], amplitude: [0.38, -0.14, 0.10], frequency: [1, 2, 3]}
    circle: {center: [0, -0.42, 0.12], radius: 0.17}
    box: {a: [-0.30, -0.30], b: [0.30, -0.30], z_high: 0.26, z_low: 0.05}
```

- Without `default_target`, the target starts where the first end effector is at `home`.
- `paths` drive the "Play a path" buttons and the browser self-test. Only the
  paths a file lists get a button. With `t` the path time (one loop is 2π for
  the first two, 7.5 for `box`):
  - `lissajous`: `center_i + amplitude_i · sin(frequency_i · t)`, per axis; frequencies are whole numbers ≥ 0.
  - `circle`: a horizontal circle, `center + radius · (cos t, −sin t, 0)`.
  - `box`: pick and place. Down to `z_low` and back up to `z_high` at the
    spot `a` (x, y), across to `b`, down and up there, and back, with eased moves.
- The loader checks `radius > 0` and `z_low < z_high`.

## 9. Complete example: two-link planar arm with a Z stroke

```yaml
schema: robot-description/0.1
name: mini_scara
title: "Mini SCARA (example)"
base_link: base

materials:
  base: {color: "#475569"}
  arm:  {color: "#06b6d4"}

links:
  - name: base
    visuals:
      - {shape: cylinder, radius: 0.10, length: 0.40, origin: {xyz: [0, 0, 0.20]}, material: base}
  - name: link1
    visuals:
      - {shape: hull, r1: 0.07, r2: 0.06, length: 0.35, thickness: 0.08, material: arm}
  - name: link2
    visuals:
      - {shape: hull, r1: 0.06, r2: 0.05, length: 0.30, thickness: 0.07, material: arm}
  - name: quill
    visuals:
      - {shape: cylinder, radius: 0.012, length: 0.48, origin: {xyz: [0, 0, 0.24]}, material: base}

joints:
  - {name: q1, type: revolute, parent: base, child: link1,
     origin: {xyz: [0, 0, 0.40]}, axis: [0, 0, 1],
     limits: {lower: "-135deg", upper: "135deg"}, display: {unit: deg}}
  - {name: q2, type: revolute, parent: link1, child: link2,
     origin: {xyz: [0.35, 0, 0.09]}, axis: [0, 0, 1],
     limits: {lower: "-140deg", upper: "140deg"}, display: {unit: deg}}
  - {name: q3, type: prismatic, parent: link2, child: quill,
     origin: {xyz: [0.30, 0, 0]}, axis: [0, 0, -1],
     limits: {lower: "0mm", upper: "300mm"}, display: {unit: mm}}

end_effectors:
  - {name: tool, parent: quill, origin: {xyz: [0, 0, -0.10]}}

ik:
  solver: dls
  orientation: none

home: {q1: 0, q2: 0, q3: "150mm"}
```

The real `robots/scara.yaml` and `robots/articulated.yaml` were converted from
v4's `ROBOT_GEOMETRY` and mesh builders in Phase 1.5 Step 2:
`backend/tests/test_robot_conversion.py` checks every part, joint frame and
TCP against the v4 baselines after the Y-up → Z-up conversion.

## 10. Loaded model served to the frontend

`GET /api/robots/{name}` returns the file **after** loading: SI numbers only,
defaults filled in, plus derived fields:

```json
{
  "schema": "robot-description/0.1",
  "name": "mini_scara",
  "title": "Mini SCARA (example)",
  "joint_order": ["q1", "q2", "q3"],
  "materials": {...}, "links": [...], "joints": [...], "end_effectors": [...],
  "ik": {...}, "collision": {...}, "display": {...},
  "home": [0.0, 0.0, 0.15]
}
```

In the served form:

- Every shape is `{shape, params, origin, name, material, collide}`, with the
  shape fields in `params` (a cylinder always has `radius_top` and
  `radius_bottom`).
- Every joint has `limits` (`lower`, `upper`, `velocity`, `acceleration`,
  `null` when absent), a unit-length `axis`, a `label` (its `display.label`
  or its name) and a `display_unit`.
- A joint the file describes by a D-H row (§4a) also has `dh: {theta, d, a,
  alpha}` (SI), next to the `origin` and `axis` computed from it. Other joints
  have no `dh` key, so robots without D-H rows are served as before.
- A `mesh` shape's `params` are `{uri, scale}`, with `scale` always three
  factors `[x, y, z]`, and its `collide` is always `false`.
- `home` is a list in `joint_order`.
- `display.paths` always has the keys `lissajous`, `circle` and `box`, `null` for a path the file doesn't list.
- `schema` is the file's. A **0.2** file is also served with `mount: {type,
  height}` (the floor at 0 when the file has none) and `builder` (or `null`).
  A mimic joint has `mimic: {joint, multiplier, offset}` (SI) and is not in
  `joint_order`; an end effector with a tool has `tool: {type, length,
  grip}`. A capsule's `params` are `{radius, length}`; a part's are `{kind,
  params, finish}` and its `collide` is always `false`. A 0.1 file is served
  without any of these keys, exactly as before Phase 7.

Loader code: `backend/src/robotic_simulator/model/`.

## 11. Validation errors

The loader reports every problem with its file path, YAML line and a fix
hint. For example:

```
robots/mini_scara.yaml:30: joint 'q2': limits.lower (-140deg) > limits.upper (-150deg)
robots/mini_scara.yaml:31: joint 'q3': child 'quil' is not a link (did you mean 'quill'?)
robots/mini_scara.yaml:42: home.q3: '150deg' is an angle, but a length is needed here, like 0.15 or "150mm"
```

All problems in a file are reported at once, in line order. The list of
checks is in `backend/tests/test_model_loader.py`: unknown fields and
shapes, wrong units, broken references, tree errors (two parents, loops,
unconnected links), limits, home values and more.

Beginner-friendly errors are a requirement, not a nice-to-have.

## 12. Compatibility with URDF (✅ Phase 6)

URDF is the robot format of ROS. Phase 6 imports and exports **a subset** of it
([ADR-0018](adr/0018-glb-meshes-and-urdf.md)): ✅ import (P6-T3), ✅ export
(P6-T4), both in the [robot editor](ROBOT_EDITOR.md) (`POST /api/editor/urdf/import`,
`GET /api/editor/robots/{name}.urdf`). The robot file stays the source of
truth; a round trip keeps FK exactly.

| This format | URDF | Import | Export |
|---|---|---|---|
| `links[]` | `<link>` | ✔ | ✔ |
| `visuals`, `collisions`: box, cylinder, sphere | `<visual>`, `<collision>` with `<box>`, `<cylinder>`, `<sphere>` | ✔ | ✔ |
| `mesh` (`.glb`) | `<mesh filename="….glb">` | ✔ (copied when uploaded with the URDF) | ✔ |
| `mesh` (converted, ✅ Phase 7) | `<mesh filename="….stl">` (binary or ASCII) or `….obj` | converted to GLB when the file is uploaded with the URDF; a link with no `<collision>` gets a bounding `capsule`, with a warning | ✔ (as the `.glb`) |
| other mesh files (`.dae`, …), or a mesh not uploaded | `<mesh>` | a placeholder box, with a warning naming the file | — |
| `hull` | — | — | a box around it, with a warning |
| `capsule` (0.2) | — | from a mesh link without collision (above) | its bounding cylinder, with a warning |
| `part` (0.2) | — | — | left out, with a warning (its capsules carry the collision) |
| `joints[]`: revolute, continuous, prismatic, fixed; `origin`, `axis`, `limits` | `<joint>` with `<origin>`, `<axis>`, `<limit>` | ✔ | ✔ |
| `mimic` (0.2) | `<mimic joint multiplier offset>` | ✔ (a follower of a follower follows the first leader; limits that don't hold over the leader's range are dropped, with a warning) | ✔ |
| `mount` (0.2) | a root link `world` and one fixed joint to the base | ✔ when the joint is a floor, wall or ceiling pose on the Z axis; otherwise kept as an ordinary fixed joint | ✔ (`world_mount`) |
| a `dh` row (§4a) | — | — | written as its `origin` (URDF has no D-H) |
| `end_effectors` | a fixed joint to an empty link | — | ✔ |
| `hardware` | — | — | an XML comment |
| `ik`, `collision`, `display`, `home` | — | defaults | not exported |
| — | `<transmission>`, `<gazebo>`, `<ros2_control>`, xacro | skipped, with a warning each | — |

Import parses with the standard XML parser and refuses `<!ENTITY>`: a URDF
can't make the backend read a file or the network. It also refuses, before
any work, a text over 5 million characters or more than 2,000 links or
joints. Unit strings are resolved
on export (URDF is in metres and radians).

**Mesh files (✅ Phase 7, [ADR-0021](adr/0021-mesh-formats-and-collision-capsules.md)).**
`POST /api/editor/urdf/import` also takes `meshes: {"<file name>": "<base64>"}`:
the STL, OBJ or GLB files the URDF names. A `<mesh filename>` is matched by
its last path part only (`package://arm/meshes/link1.STL` finds `link1.STL`),
so nothing outside the uploaded files is ever read. Each file may be up to
5 MB, 50 MB in all. STL and OBJ are converted to GLB in pure Python
(`model/mesh_convert.py`, written with `model/glb.py`): the URDF mesh is in
its link frame (Z-up), so each point `(x, y, z)` is written as glTF
`(x, z, −y)` and the viewer's Y-up turn brings it back. The GLBs are written
to the user robots folder under `meshes/<robot>/<file>.glb` (the uri the
mesh shape gets), so they draw once the imported robot is saved (§13).

## 13. Robots made in the robot editor (✅ Phase 6)

The robot editor (the **Build** place, `/#/build`, ✅ P6-T6 and P6-T7, walk-through in
[ROBOT_EDITOR.md](ROBOT_EDITOR.md),
[ADR-0016](adr/0016-robot-editor-ui.md)) saves robot files in the **user data
folder** ([ADR-0019](adr/0019-editor-files-and-hardware-setup.md)), not in the
repository:

```
~/.robotic_simulator/      ROBOTIC_SIMULATOR_HOME or --data-dir moves it
  robots/<name>.yaml       this format, written by the editor
  robots/meshes/…          their meshes
  profiles/<name>.yaml     hardware profiles from the hardware setup
```

- `GET /api/robots` lists the built-in robots (`robots/` in the repository,
  `source: "builtin"`) and the user's (`source: "user"`). A user robot can't
  take a built-in name, and only user robots can be overwritten or deleted.
- Names are `[a-z0-9_-]{1,64}`. Writes are atomic, and nothing outside the
  folder is touched (`..`, absolute paths and reserved names are refused).
- A saved file is an ordinary robot file: edit it by hand, copy it into
  `robots/`, or share it.

## 14. Robot description 0.2 (✅ Phase 7)

Write `schema: robot-description/0.2` to use the fields below
([ADR-0024](adr/0024-robot-mounts.md)). Any 0.1 file is also a valid 0.2 file
apart from its schema line. A 0.1 file that uses a 0.2 field is refused,
naming the field ("mount is a robot-description/0.2 feature: change the
first line to 'schema: robot-description/0.2'"). Test robot with every field:
`backend/tests/data/robots_v02/gripper_arm.yaml`.

### 14a. Mount (✅)

```yaml
mount: {type: ceiling, height: 2.2m}   # floor | wall | ceiling; height above the floor
```

One base transform, [ADR-0024](adr/0024-robot-mounts.md): `floor` is the
identity raised by `height`; `wall` turns the base 90° about world Y, so its
Z points along world +X (the wall is the plane x = 0); `ceiling` turns it 180°
about world X, so its Z points down. `height` is 0 or more (a ceiling needs
more than 0). FK (`kinematics/fk.py`, `mount_transform`) starts the base link
at this transform, so every frame, the TCP, IK targets and the collision
floor (z = 0) are in world coordinates. `ik.workspace` is in world
coordinates too. Joint values, and so hardware, don't depend on the mount.
The viewer puts the base link frame at the same transform.

### 14b. Mimic joints (✅)

```yaml
- {name: finger_l_joint, type: prismatic, parent: quill, child: finger_l, axis: [0, 1, 0],
   limits: {lower: 0, upper: 25mm}}
- {name: finger_r_joint, type: prismatic, parent: quill, child: finger_r, axis: [0, 1, 0],
   limits: {lower: -25mm, upper: 0}, mimic: {joint: finger_l_joint, multiplier: -1, offset: 0}}
```

The joint's value is `multiplier × leader + offset` ([ADR-0022](adr/0022-mimic-joints.md);
`offset` in rad or m, unit strings allowed). A mimic joint is **not in the
joint vector** (`joint_order`, `home`, sliders, IK, hardware). FK computes its
value, the Jacobian adds `multiplier` × its column to the leader's (the chain
rule), and collision checks see it. The loader refuses, naming the joint: a
leader that doesn't exist, is fixed, is the joint itself or is itself a mimic
joint (no chains, so no loops); a turning joint following a sliding one or the
other way round; limits that the joint would pass over the leader's range
(limits are optional: without them the follower's range is the leader's);
a `hardware` block ("`finger_r_joint` follows `finger_l_joint`, so it is never a
hardware channel; map `finger_l_joint` instead"); and a mimic joint in `home`
or `collision.sweep`.

**Joint values in the viewer.** The backend's `state` messages carry `q` in
`joint_order` only; the served model carries each follower's coupling, and
`viewer/buildRobot.ts` sets the follower to `multiplier × q[leader] + offset`,
the same multiply-add the backend's FK does. No WebSocket change.

### 14c. Capsule (✅)

`{shape: capsule, radius, length}`: the points within `radius` of a segment
of `length` along local Z, centred on the origin ([ADR-0021](adr/0021-mesh-formats-and-collision-capsules.md)).
`length` may be 0 (a sphere). A capsule is drawn and, with `collide: true`
(the default), checked for collisions against every other shape and the
floor (`collision/shapes.py`, the same samples and inside test in the
browser's `collision/shapes.ts`). The URDF import fits one around a mesh link
without collision.

### 14d. Part (✅ accepted and drawn in detail)

```yaml
- {shape: part, kind: housing, params: {radius: 0.035, length: 0.2, bolts: 6}, finish: matte, material: arm}
```

A procedural CAD part (ADR-0023), written by the robot builder: `kind` is one
of `housing`, `flange`, `plate`, `tube`, `tslot_beam`, `rail`, `carriage`,
`telescopic`, `quill`, `pedestal`, `base_plate`, `riser`, `u_yoke`, `tool`;
`params` are kind-specific numbers (SI), strings, booleans or number lists;
`finish` is `metallic`, `matte` or `gloss`; the colour is the `material`'s.
A part is **drawn only** (`collide: true` or a part under `collisions` is
refused): give the link a capsule for collisions. The viewer draws each kind
as a detailed procedural part (✅ P7-T9, `frontend/src/viewer/cad/`): round
kinds (housing, flange, tube, quill, pedestal, riser, telescopic, tool) run
along local z, `radius` × `length`; the others fill `size` (or `length` ×
`width` × `height`); `u_yoke` takes `radius`, `gap`, `drop`, `thickness`.
Optional params: `bolts` (housing, flange, pedestal, riser), `continuous`,
`cable`, `ribs` (housing), `wall`, `collars` (tube), `stages` (telescopic),
`splines` (quill), `corner`, `cover` (plate), `holes`, `hole` (base_plate),
`pitch` (rail), `type` (tool) and `accent` (`"#rrggbb"`). Unknown params are
ignored and missing ones get defaults. `finish` sets metalness and roughness
(metallic, matte, gloss); bolts, caps and seals use fixed detail colours.

### 14e. Tool (✅ accepted)

```yaml
end_effectors:
  - {name: tcp, parent: quill, origin: {xyz: [0, 0, -0.08]}, tool: {type: gripper2, length: 80mm, grip: 0.5}}
```

`type` is `flange`, `gripper2`, `gripper3`, `vacuum`, `magnet`, `torch`,
`spindle`, `pen` or `camera`; `length` is flange to TCP; `grip` (0 to 1) how
far a gripper is open. It is kept and served as data; the end effector's
`origin` is still the TCP (the builder writes both), and the tool body is
drawn from the builder's parts.

### 14f. Builder (✅ accepted as data)

```yaml
builder: {template: arm_2dof, parts: [{kind: housing, joint: q1}], styles: {housing: round}, paint: {scheme: orange}}
```

The robot builder's own record, so its build list reopens as built
(ADR-0023). Any keys are kept and served unchanged; nothing else reads them:
the links, joints and shapes the builder generated are written out in full.
