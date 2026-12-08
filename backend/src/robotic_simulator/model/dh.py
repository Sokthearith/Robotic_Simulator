"""Denavit–Hartenberg rows in the robot description (ADR-0017, ROBOT_DESCRIPTION.md §4a).

The **standard (distal)** convention: from frame *i−1*, turn θ about z, move d
along z, move a along the new x, turn α about the new x::

    A_i = Rz(θ_i + q) · Tz(d_i) · Tx(a_i) · Rx(α_i)      (revolute; prismatic: d_i + q)

The loader turns each row into an ordinary joint, so FK, IK, collision, the
viewer and URDF export don't know D-H exists:

- **joint origin** = ``G_parent · Rz(θ) · Tz(d)``, **axis** = z. Since Rz
  and Tz commute, ``Rz(θ) · Tz(d) · Rz(q) = Rz(θ + q) · Tz(d)`` and
  ``Rz(θ) · Tz(d) · Tz(q) = Rz(θ) · Tz(d + q)``: the joint's motion is the
  row's variable.
- The rest of the row, ``G = Tx(a) · Rx(α)``, is where the next row starts:
  the child link's **D-H frame** is ``link frame · G``. ``G`` is the identity
  for the base link and for the child of an ``origin`` joint, so D-H rows and
  origin joints mix in one chain.

So a D-H joint's child link frame sits on the joint axis with x along the
link (``a``), the natural place to draw it; ``dh_frames`` gives the D-H
frames themselves (for the kinematic diagram).

Pure functions, numpy only.
"""

from __future__ import annotations

import math
from collections.abc import Mapping

import numpy as np

from robotic_simulator.model import robot as m


def dh_matrix(theta: float, d: float, a: float, alpha: float) -> np.ndarray:
    """``A = Rz(θ) · Tz(d) · Tx(a) · Rx(α)``, a (4, 4) transform."""
    ct, st = math.cos(theta), math.sin(theta)
    ca, sa = math.cos(alpha), math.sin(alpha)
    return np.array(
        [
            [ct, -st * ca, st * sa, a * ct],
            [st, ct * ca, -ct * sa, a * st],
            [0.0, sa, ca, d],
            [0.0, 0.0, 0.0, 1.0],
        ]
    )


def tail(row: m.DhRow) -> np.ndarray:
    """``G = Tx(a) · Rx(α)``: from the child link frame to the row's D-H frame."""
    return dh_matrix(0.0, 0.0, row.a, row.alpha)


def head(row: m.DhRow) -> np.ndarray:
    """``Rz(θ) · Tz(d)``: the part of the row before the joint's motion."""
    return dh_matrix(row.theta, row.d, 0.0, 0.0)


def joint_origin(row: m.DhRow, parent: m.DhRow | None) -> m.Origin:
    """The joint origin of a D-H row whose parent link's joint had row ``parent``
    (``None``: the base link, or the child of an ``origin`` joint)."""
    start = tail(parent) if parent is not None else np.eye(4)
    return origin_of(start @ head(row))


def origin_of(t: np.ndarray) -> m.Origin:
    """A (4, 4) rigid transform as ``xyz`` and URDF ``rpy`` (R = Rz(y) · Ry(p) · Rx(r))."""
    r = t[:3, :3]
    cos_pitch = math.hypot(r[0, 0], r[1, 0])
    pitch = math.atan2(-r[2, 0], cos_pitch)
    if cos_pitch > 1e-12:
        roll = math.atan2(r[2, 1], r[2, 2])
        yaw = math.atan2(r[1, 0], r[0, 0])
    else:  # pitch ±90°: only roll ∓ yaw is defined. With yaw = 0, R[1] = (0, cos r, -sin r)
        roll = math.atan2(-r[1, 2], r[1, 1])
        yaw = 0.0
    xyz = (float(t[0, 3]), float(t[1, 3]), float(t[2, 3]))
    return m.Origin(xyz=xyz, rpy=(roll, pitch, yaw))


def dh_frames(model: m.RobotModel, links: Mapping[str, np.ndarray]) -> dict[str, np.ndarray]:
    """Each D-H joint's frame *i* (world, (4, 4)), by joint name, from the link frames
    ``links`` of a forward kinematics result: ``links[child] · Tx(a) · Rx(α)``."""
    return {j.name: links[j.child] @ tail(j.dh) for j in model.joints if j.dh is not None}
