# Robot Description Format, `robot-description/0.1`

> Status: 📋 **draft spec**. It will be implemented in Phase 1.5 Step 2, and
> may change until then. Decision record: [ADR-0003](adr/0003-robot-description-format.md).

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
- **Names:** `snake_case` and unique within the file.

## 2. Top-level structure

```yaml
schema: robot-description/0.1   # required, exact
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
home:        { <joint_name>: <value> }  # optional; default 0 (or nearest in-limit value)
```

## 3. Links

```yaml
- name: link1
  visuals:                        # optional list of primitives
    - shape: box                  # box | cylinder | sphere | hull | mesh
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
| `cylinder` | `radius`, `length` (or `radius_top`, `radius_bottom`) | Axis along local **Z** (unlike Three.js, which uses Y; the viewer converts) |
| `sphere` | `radius` | |
| `hull` | `r1`, `r2`, `length`, `thickness` | 2D convex hull of a circle r1 at the origin and a circle r2 at +X·length, extruded along Z. The rounded link-plate shape from v4 |
| `mesh` | `uri: meshes/x.glb`, `scale` | 🔮 Phase 6 (CAD/GLB). Collision uses its convex hull |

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
- **Mimic joints** (e.g. gripper fingers): 🔮 later, as
  `mimic: {joint: finger_left, multiplier: -1, offset: 0}`.
- **Joint vector order:** the order of non-fixed joints in the file. This is
  the order used everywhere: API, sliders and hardware.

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

## 7. Hardware mapping (📋 Phase 3, schema reserved now)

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
robot can run on different hardware. See [HARDWARE_ABSTRACTION.md](HARDWARE_ABSTRACTION.md).

## 8. Collision block

```yaml
collision:
  ignore_pairs:               # in addition to the defaults
    - [link1, link3]
  floor: true                 # check against the z = 0 plane
```

**Defaults:** pairs of links connected directly by a joint are ignored, and so
are shapes within the same link (this matches v4's "different body" rule).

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

The real `robots/scara.yaml` and `robots/articulated.yaml` are converted from
v4's `ROBOT_GEOMETRY` and mesh builders in Phase 1.5 Step 2. See
[PLAN-phase-1.5.md](PLAN-phase-1.5.md).

## 10. Loaded model served to the frontend

`GET /api/robots/{name}` returns the file **after** loading: SI numbers only,
defaults filled in, plus derived fields:

```json
{
  "schema": "robot-description/0.1",
  "name": "mini_scara",
  "joint_order": ["q1", "q2", "q3"],
  "links": [...], "joints": [...], "end_effectors": [...],
  "home": [0.0, 0.0, 0.15]
}
```

## 11. Validation errors

The loader reports every problem with its file path, YAML line and a fix
hint. For example:

```
robots/mini_scara.yaml:31: joint 'q3': child 'quil' is not a link (did you mean 'quill'?)
robots/mini_scara.yaml:24: joint 'q2': limits.lower (-140deg) > limits.upper (-150deg)
```

Beginner-friendly errors are a requirement, not a nice-to-have.

## 12. Compatibility with URDF (🔮 Phase 6)

| This format | URDF |
|---|---|
| `links[].visuals` | `<link><visual>` (box, cylinder, sphere, mesh; `hull` exported as mesh) |
| `joints[]` origin, axis, limits | `<joint>` same fields |
| `end_effectors` | fixed joint + empty link |
| `hardware`, `ik`, `display`, unit strings | not exported (or kept as `<!-- -->` comments / a ros2_control block) |
