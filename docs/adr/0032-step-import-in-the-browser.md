# ADR-0032: STEP import, read in the browser and placed by the backend

- **Status:** Accepted (owner, 2026-12-09)
- **Date:** 2026-12-09
- **Deciders:** project owner
- **Amends:** [ADR-0021](0021-mesh-formats-and-collision-capsules.md) (mesh formats)

## Context
The owner asked to draw a robot from their own CAD: a STEP assembly (for
example exported from SOLIDWORKS), each CAD part assigned to a link so it
moves with its joint. STEP was cut from Phase 6 (2026-12-08) and is now back.
Today meshes come in only with a URDF (STL, OBJ, GLB), converted to GLB in pure
Python (ADR-0021). STEP is a B-rep format: turning it into triangles needs
OpenCascade (OCCT); nothing small in pure Python reads it.

## Options considered
1. **OCCT in Python** (`cadquery-ocp`, `cascadio`). 30–70 MB wheels per Python
   version; no wheel yet for the owner's Python 3.15, `cascadio` needs 3.12+.
2. **gmsh** (Python wheel with OCCT, any Python). 40 MB; GPLv2+, which would
   tie the project's open licence decision (ROADMAP decision 3).
3. **occt-import-js in the browser** (OCCT compiled to WebAssembly, LGPL-2.1,
   an npm dependency loaded only when a STEP file is imported). It returns
   triangles per part with the assembly's names and colours. The browser only
   tessellates; the backend still validates, places, converts and stores.

## Decision
Option 3. The editor reads the STEP file with `occt-import-js` (lazy-loaded,
no CDN), lists its parts and lets the user assign each to a link (or leave it
out). It posts the triangles, the assignment and the CAD frame (units, which
axis is up, an offset) to the backend. The backend computes the zero-pose link
frames with its own forward kinematics (ADR-0001), moves each part into its
link's frame, writes one GLB per link in `robots/meshes/<robot>/` (ADR-0021's
writer and limits), adds `mesh` visuals and fits a collision capsule to each
link's parts. The CAD must be modelled in the robot's zero pose.

## Consequences
- One new npm dependency (~11 MB unpacked, its own chunk); no new Python one.
- STEP colours may be kept as the part's material; textures are not.
- Works only for robots in the user folder (a built-in robot is saved as a
  copy first), like the URDF import's meshes.
- Robot files are unchanged: the result is ordinary `mesh` visuals.

## Revisit if
OCCT wheels cover every Python the project supports, or the browser chunk is
too slow on the machines the owner uses.
