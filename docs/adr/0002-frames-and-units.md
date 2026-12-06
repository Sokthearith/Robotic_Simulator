# ADR-0002: Z-up, right-handed frames and SI units internally

- **Status:** Accepted (adopted as the recommended default on 2026-12-06; the project owner raised no objection)
- **Date:** 2026-12-06

## Context
v4 uses Three.js's **Y-up** world. Its API mixes degrees and millimetres
(`q_ui`) with radians and metres (`q_raw`). The roadmap includes URDF
import/export, ROS 2 interoperability and CAD import, which all use **Z-up**
(ROS REP-103) and SI units. Changing conventions after hardware, CAD and URDF
code exist would touch everything.

## Options considered
1. **Keep Y-up.** No change to v4. Every URDF, CAD and ROS conversion needs an
   axis swap, and users following ROS tutorials see mismatched axes.
2. **Z-up, SI (REP-103).** Matches URDF, ROS and most CAD. The viewer needs one
   root rotation.

## Decision
Option 2:
- Right-handed frames, **Z-up**, X forward (for mobile bases), Y left.
- Internal and wire units: **metres, radians, seconds**, and kg/N/N·m where needed.
- Prismatic joint positions in metres, revolute in radians.
- Degrees and millimetres appear only in:
  - the UI display;
  - human-written robot files, as explicit strings like `"90deg"` or
    `"150mm"`. Bare numbers are SI.
- The Three.js viewer puts the whole robot under a root group with
  `rotation.x = -π/2`, and nowhere else.

## Consequences
- The v4 geometry is converted when the robots are rewritten as description
  files (Phase 1.5 Step 2). Regression baselines from v4 are compared after
  the frame conversion (y_v4 → z_new, z_v4 → −y_new).
- Step 1 (the module split) keeps v4 conventions so its baselines compare
  one-to-one. The switch happens in Step 2.

## Revisit if
Never expected.
