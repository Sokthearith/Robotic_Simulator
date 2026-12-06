"""A tiny, obviously-correct FK for tests only: walk the tree, multiply 4x4s.

Used in Step 2 to check the converted robot files against v4 before the real
``kinematics.fk`` exists (Step 3 compares that one against this behaviour too).
Matrices are row-major nested lists.
"""

from __future__ import annotations

import math
from collections.abc import Sequence

from robotic_simulator.model.robot import Origin, RobotModel

Mat = list[list[float]]

IDENTITY: Mat = [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]
# v4 (Y-up) -> new (Z-up): (x, y, z) -> (x, -z, y), i.e. a +90 deg turn about X (ADR-0002).
V4_TO_ZUP: Mat = [[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1]]


def matmul(a: Mat, b: Mat) -> Mat:
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def rot3(axis: Sequence[float], angle: float) -> list[list[float]]:
    """Rodrigues: rotation by ``angle`` about the unit vector ``axis``."""
    x, y, z = axis
    c, s, t = math.cos(angle), math.sin(angle), 1 - math.cos(angle)
    return [
        [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
        [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
        [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
    ]


def homogeneous(r: list[list[float]], p: Sequence[float]) -> Mat:
    return [[*r[0], p[0]], [*r[1], p[1]], [*r[2], p[2]], [0.0, 0.0, 0.0, 1.0]]


def origin_matrix(o: Origin) -> Mat:
    roll, pitch, yaw = o.rpy  # URDF: R = Rz(yaw) Ry(pitch) Rx(roll)
    r = matmul(
        homogeneous(rot3((0, 0, 1), yaw), (0, 0, 0)),
        matmul(
            homogeneous(rot3((0, 1, 0), pitch), (0, 0, 0)),
            homogeneous(rot3((1, 0, 0), roll), (0, 0, 0)),
        ),
    )
    r[0][3], r[1][3], r[2][3] = o.xyz
    return r


def link_poses(model: RobotModel, q: Sequence[float]) -> dict[str, Mat]:
    """World pose of every link frame for the joint vector ``q`` (SI units)."""
    values = dict(zip(model.joint_order, q, strict=True))
    poses = {model.base_link: IDENTITY}
    pending = list(model.joints)
    while pending:
        for joint in list(pending):
            if joint.parent not in poses:
                continue
            pending.remove(joint)
            t = matmul(poses[joint.parent], origin_matrix(joint.origin))
            v = values.get(joint.name, 0.0)
            if joint.type in ("revolute", "continuous"):
                t = matmul(t, homogeneous(rot3(joint.axis, v), (0, 0, 0)))
            elif joint.type == "prismatic":
                t = matmul(t, homogeneous(rot3((0, 0, 1), 0), [a * v for a in joint.axis]))
            poses[joint.child] = t
    return poses


def end_effector_pose(model: RobotModel, q: Sequence[float], name: str) -> Mat:
    ee = next(e for e in model.end_effectors if e.name == name)
    return matmul(link_poses(model, q)[ee.parent], origin_matrix(ee.origin))


def column(m: Mat, k: int) -> list[float]:
    return [m[0][k], m[1][k], m[2][k]]


def position(m: Mat) -> list[float]:
    return column(m, 3)


def from_three(elements: Sequence[float]) -> Mat:
    """A three.js ``Matrix4.toArray()`` (column-major) as a row-major matrix."""
    return [[elements[c * 4 + r] for c in range(4)] for r in range(4)]


def v4_to_zup(m: Mat) -> Mat:
    return matmul(V4_TO_ZUP, m)
