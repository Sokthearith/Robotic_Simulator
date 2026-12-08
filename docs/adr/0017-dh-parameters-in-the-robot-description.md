# ADR-0017: D-H parameters in the robot description

- **Status:** Accepted by delegation (owner, 2026-12-08); the owner may overrule
- **Date:** 2026-12-08
- **Deciders:** window 1 (coordinator), by the owner's delegation for Phases 5–6

## Context
The owner's v6 prototype (`legacy/v6/frontend/js/kinematics.js`) describes a
robot by **Denavit–Hartenberg** rows (θ, d, a, α per joint, standard
convention: d along z₍ᵢ₋₁₎, then a along xᵢ) and computes FK in JavaScript.
Our robot description ([ADR-0003](0003-robot-description-format.md),
ROBOT_DESCRIPTION.md) gives each joint an `origin` (xyz, rpy) and an `axis`,
like URDF, and kinematics run in Python
([ADR-0001](0001-kinematics-in-python-backend.md)). Students and the owner
think in D-H; URDF and the rest of the code think in origins.

## Options considered
1. **Origins only;** the editor converts D-H to origins when saving.
   - Pro: no format change.
   - Con: the D-H numbers are lost in the file; a hand-edited file can't use
     them.
2. **D-H as an alternative to `origin` in the robot file**, converted to
   origins by the Python loader. A joint has either `origin` + `axis` or
   `dh: {theta, d, a, alpha}` (standard convention; units as everywhere:
   `"90deg"`, `"150mm"` strings allowed). The joint variable adds to θ
   (revolute) or d (prismatic). The loaded model is the same tree as before,
   so FK, IK, collision, the viewer and URDF export don't change.
   - Pro: the file keeps what the user wrote; one FK in Python; the editor
     shows D-H and origins side by side.
   - Con: the loader gains a conversion with its own tests; mixing D-H and
     origin joints in one chain must be defined (allowed: each D-H row is
     relative to the previous joint's D-H frame, which the loader tracks).
3. **D-H FK as a second kinematics path.**
   - Pro: textbook formulas.
   - Con: two FK implementations to keep equal.

## Decision
Option 2, **standard (distal) D-H** as in v6. The modified (Craig)
convention is not supported in Phase 6; the loader says so if
`convention: modified` is given. `display` may ask for the D-H frames to be
drawn.

## Consequences
- The editor and the kinematic diagram read and write `dh` rows; the backend
  returns the joint frames for the diagram, so the browser never computes FK.
- URDF export writes origins (URDF has no D-H); import gives origins.
- Follow-up: P6-T1 (schema, docs), P6-T2 (loader conversion and tests).

## Revisit if
Users ask for the modified convention or for D-H export to other tools.
