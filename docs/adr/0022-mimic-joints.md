# ADR-0022: Mimic joints

- **Status:** Accepted by delegation (coordinator, 2026-12-08); the owner may overrule
- **Date:** 2026-12-08
- **Deciders:** coordinator, by the owner's delegation for Phase 7

## Context
Grippers have fingers that move together, and URDF expresses that with
`<mimic joint= multiplier= offset=>`. v7.4's builder grippers and its demo
URDF use it. Our robot description marks mimic 🔮 and the URDF import
drops `<mimic>` with a warning.

## Options considered
1. **Keep dropping mimic**: the follower becomes an ordinary joint.
   - Con: a gripper becomes two independent joints; IK and the joint
     vector grow; URDFs from ROS lose meaning.
2. **Mimic in the model**: `mimic: {joint, multiplier, offset}` on a joint;
   its value is `multiplier × q[joint] + offset` (radians or metres);
   it is **not** in the joint vector; FK, the Jacobian (through the chain
   rule), IK, collision and the viewer use the computed value; URDF import
   and export map it one to one.

## Decision
Option 2. A mimic joint follows exactly one non-mimic joint (no chains of
mimics, no loops), of a compatible type; its limits, if given, must hold
over the leader's range or the loader refuses the file. A mimic joint is
never a hardware channel: a mapping or profile that names one is refused
in plain words ("`finger_r` follows `finger_l`; map `finger_l`").

## Consequences
- The served model lists mimic joints separately, so the UI shows a
  follower but no slider for it.
- `robot-description/0.2` ([ADR-0024](0024-robot-mounts.md)) carries the field.
- Follow-up: P7-T5 (model and kinematics), P7-T6 (URDF import), P7-T12 (builder grippers).

## Revisit if
A robot needs a follower of a follower, or a non-linear coupling.
