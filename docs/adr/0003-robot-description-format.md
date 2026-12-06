# ADR-0003: URDF-like robot description in YAML

- **Status:** Accepted (YAML chosen as the recommended default on 2026-12-06; the project owner raised no objection)
- **Date:** 2026-12-06

## Context
The spec needs one robot description used by the viewer, kinematics,
simulator and hardware layer. It must cover links, joints, axes, limits, zero
offsets, gear ratios, visual and collision geometry, hardware mapping,
branched trees and multiple end effectors. Beginners will write these files by
hand. URDF/ROS 2 interoperability is a future goal.

## Options considered
1. **URDF (XML) as the native format.** It's a standard, but verbose. It has
   no natural place for device and channel mapping or encoder configuration,
   and only limited unit handling. Hard for beginners.
2. **Own JSON format.** Easy to parse everywhere, but has no comments.
3. **Own YAML format, URDF-shaped.** Readable, allows comments, and maps
   almost one-to-one to URDF links and joints. It needs a YAML parser, but
   only in the backend: the backend serves parsed JSON to the browser.

## Decision
Option 3. Files live in `robots/*.yaml`, versioned with
`schema: robot-description/0.1`. A JSON Schema validates them (YAML is
validated against it after parsing). The full spec is in
[ROBOT_DESCRIPTION.md](../ROBOT_DESCRIPTION.md).

## Consequences
- The structure follows URDF (links, joints, origin xyz/rpy, axis, limits), so
  URDF export and import (Phase 6) are mostly mechanical.
- Extras beyond URDF (unit strings, `hardware` mapping, `ik` solver choice,
  `display` hints, collision ignore pairs) live in clearly separated blocks.
- The backend serves the loaded, SI-normalized model as JSON at
  `GET /api/robots/{id}`.

## Revisit if
Editing files by hand turns out to be rare because a GUI robot editor covers
it. YAML would still work, since the editor writes the same files.
