"""Workspace pre-projection: move an IK target out of forbidden regions.

Runs before any IK solver, from the ``ik.workspace`` block of the robot file
(docs/ROBOT_DESCRIPTION.md §6). It's a policy, not a reach check: it moves
targets that are reachable but unwanted (inside the pedestal, under the floor).
Reach limits belong to the solver.

Order, as in v4: every keep-out cylinder first, then the floor clearance.
"""

from __future__ import annotations

import math
from collections.abc import Sequence

import numpy as np

from robotic_simulator.model.robot import IkConfig

AXIS_EPS = 1e-6
"""m: a target this close to a cylinder's axis has no radial direction; it is pushed along +X."""


def project_target(ik: IkConfig, xyz: Sequence[float]) -> tuple[np.ndarray, bool]:
    """Return ``(target, moved)``: ``xyz`` projected out of the keep-out zones.

    - **Keep-out cylinder** (vertical, from the floor up to ``z_max``): a target
      inside it is pushed radially out to its surface, keeping its height.
    - **Floor clearance:** a target below it is raised to it.

    ``moved`` is True when the target changed.
    """
    p = np.array(xyz, dtype=float)
    if p.shape != (3,) or not np.all(np.isfinite(p)):
        raise ValueError(f"IK target must be three finite numbers, got {list(xyz)!r}")
    moved = False

    for cyl in ik.keepout_cylinders:
        if p[2] >= cyl.z_max:
            continue
        dx, dy = p[0] - cyl.center[0], p[1] - cyl.center[1]
        r = math.hypot(dx, dy)
        if r >= cyl.radius:
            continue
        if r < AXIS_EPS:
            dx, dy, r = 1.0, 0.0, 1.0
        s = cyl.radius / r
        p[0] = cyl.center[0] + dx * s
        p[1] = cyl.center[1] + dy * s
        moved = True

    if ik.floor_clearance is not None and p[2] < ik.floor_clearance:
        p[2] = ik.floor_clearance
        moved = True

    return p, moved
