# ADR-0024: Floor, wall and ceiling mounts in the robot file (`robot-description/0.2`)

- **Status:** Accepted by delegation (coordinator, 2026-12-08); the owner may overrule
- **Date:** 2026-12-08
- **Deciders:** coordinator, by the owner's delegation for Phase 7

## Context
v7.4's builder mounts a robot on the floor, a wall or the ceiling at a
height. Our world is Z-up with the floor at z = 0 ([ADR-0002](0002-frames-and-units.md)),
and `base_link` sits at the world origin. The floor collision check and
the IK workspace assume that.

## Options considered
1. **A free `world_origin: {xyz, rpy}`** for `base_link`. Pro: general.
   Con: easy to put a robot under the floor; harder for beginners.
2. **A `mount` block**: `mount: {type: floor | wall | ceiling, height}`.
   `floor`: identity (the default when the block is missing). `wall`: the
   base turned 90° about world Y so its Z points along world +X, at
   `height` above the floor. `ceiling`: turned 180° about world X, at
   `height`. The loader turns it into one base transform; FK, the collision
   floor, the IK workspace and the viewer apply it.

## Decision
Option 2, in a minor schema bump: `schema: robot-description/0.2`. The
loader reads 0.1 and 0.2; 0.2 adds `mount` and the Phase 7 fields
(`mimic`, `capsule` and `part` shapes, end-effector `tool`, `builder`).
A 0.1 file loads exactly as before (every golden value unchanged); the
editor writes 0.2 only when the draft uses a 0.2 field.

## Consequences
- FK output includes the mount: every frame and the TCP are in world
  coordinates, so the floor check (z = 0) stays right for a ceiling robot.
- Hardware is unchanged: joint values don't depend on the mount.
- URDF export writes the mount as a fixed joint from a `world` link; the
  import reads such a joint back as a mount when it matches one of the
  three, else as an ordinary fixed joint.
- Follow-up: P7-T5.

## Revisit if
Users need robots on a tilted plate or a moving base (then option 1).
