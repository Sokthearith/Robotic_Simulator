"""``ik.solver: scara_analytic``: the v4 closed-form SCARA solver, for any SCARA file.

Expects four moving joints, in this order: shoulder yaw, elbow yaw (revolute
or continuous), a Z stroke (prismatic) and a tool roll (revolute or
continuous). All four axes must be vertical, and the end effector must sit on
the tool-roll axis. The link lengths, offsets and axis signs are read from the
robot file (FK at q = 0), so no number is hardcoded.

Behaviour, as in v4 (``legacy_scara.py``):

- a target outside the ring the arm can reach is pulled radially onto it, and
  a target above or below the stroke onto its end (``target`` moves,
  ``ok=False``);
- of the two elbow branches, the one inside the joint limits and closest to
  the seed wins;
- if neither branch is inside the limits, the angles are clamped and
  ``target`` becomes the point reached;
- the tool roll holds the tool at the yaw it has at q = 0.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from robotic_simulator.kinematics.fk import forward_kinematics
from robotic_simulator.kinematics.ik import (
    IkError,
    IkProblem,
    SolverOutput,
    joint_bounds,
    register_solver,
)
from robotic_simulator.model.robot import RobotModel

VERTICAL_TOL = 1e-9
"""How far from world ±Z a joint axis may be (|1 - |a_z||)."""
CHECK_TOL = 1e-9
"""m: the closed form must match the generic FK this closely at the probe poses."""
REACH_MARGIN = 0.001
"""m: v4 keeps targets this far inside the inner and outer reach circles."""
EXPECTED = (
    ("revolute", "continuous"),
    ("revolute", "continuous"),
    ("prismatic",),
    ("revolute", "continuous"),
)
ROLES = ("shoulder yaw", "elbow yaw", "Z stroke", "tool roll")


def _wrap(a: float) -> float:
    """Angle in (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def _rot(v: np.ndarray, angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1]])


@dataclass(frozen=True)
class ScaraGeometry:
    """The planar 2R arm plus Z stroke, read from a robot file at q = 0."""

    base: np.ndarray
    """(2,) xy of the shoulder axis."""
    v1: np.ndarray
    """(2,) shoulder axis -> elbow axis at q = 0."""
    v2: np.ndarray
    """(2,) elbow axis -> end effector at q = 0."""
    signs: tuple[float, float, float]
    """+1 or -1: whether a positive shoulder, elbow and roll angle turn about +Z."""
    z0: float
    """End-effector height at q = 0."""
    dz: float
    """Height change per metre of stroke (+1 or -1)."""
    lower: np.ndarray
    upper: np.ndarray

    @property
    def l1(self) -> float:
        return float(np.linalg.norm(self.v1))

    @property
    def l2(self) -> float:
        return float(np.linalg.norm(self.v2))

    @property
    def phi1(self) -> float:
        """World angle of the shoulder->elbow line at q1 = 0."""
        return math.atan2(self.v1[1], self.v1[0])

    @property
    def delta(self) -> float:
        """Angle of the elbow->tool line relative to the shoulder->elbow line at q2 = 0."""
        return math.atan2(self.v2[1], self.v2[0]) - self.phi1

    def planar(self, q1: float, q2: float) -> np.ndarray:
        """Closed-form end-effector xy (used to check the model and to report clamped targets)."""
        s1, s2, _ = self.signs
        return self.base + _rot(self.v1 + _rot(self.v2, s2 * q2), s1 * q1)

    def position(self, q: np.ndarray) -> np.ndarray:
        xy = self.planar(q[0], q[1])
        return np.array([xy[0], xy[1], self.z0 + self.dz * q[2]])

    def reach(self) -> tuple[float, float]:
        """Inner and outer radius of the ring the end effector can reach (with v4's margin)."""
        l1, l2 = self.l1, self.l2
        s2 = self.signs[1]
        lo, hi = self.lower[1], self.upper[1]

        def radius(theta2: float) -> float:
            return math.sqrt(max(0.0, l1 * l1 + l2 * l2 + 2 * l1 * l2 * math.cos(theta2)))

        # The elbow angle (between the two links) is delta + s2*q2. It is at its
        # most folded either at a limit or, if the range crosses it, at pi.
        if not (math.isfinite(lo) and math.isfinite(hi)) or hi - lo >= 2 * math.pi:
            r_min = abs(l1 - l2)
        else:
            ends = [self.delta + s2 * lo, self.delta + s2 * hi]
            a, b = min(ends), max(ends)
            k = math.ceil((a - math.pi) / (2 * math.pi))
            crosses = math.pi + 2 * math.pi * k <= b
            r_min = abs(l1 - l2) if crosses else min(radius(a), radius(b))
        return r_min + REACH_MARGIN, l1 + l2 - REACH_MARGIN


def scara_geometry(model: RobotModel, ee: str) -> ScaraGeometry:
    """Read the SCARA geometry from ``model``; raise ``IkError`` if it isn't a SCARA."""
    joints = model.moving_joints
    where = f"robot '{model.name}' (ik.solver: scara_analytic)"
    if len(joints) != 4:
        raise IkError(
            f"{where}: needs exactly 4 moving joints ({', '.join(ROLES)}), "
            f"found {len(joints)}. Use 'solver: dls' for other arms."
        )
    for joint, types, role in zip(joints, EXPECTED, ROLES, strict=True):
        if joint.type not in types:
            raise IkError(
                f"{where}: joint '{joint.name}' should be the {role} "
                f"({' or '.join(types)}), but it is {joint.type}"
            )

    q_zero = np.zeros(4)
    fk = forward_kinematics(model, q_zero)
    for frame, role in zip(fk.joints, ROLES, strict=True):
        if abs(1.0 - abs(float(frame.axis[2]))) > VERTICAL_TOL:
            raise IkError(
                f"{where}: the {role} joint '{frame.name}' must turn or slide about a "
                f"vertical axis, but its axis is {np.round(frame.axis, 6).tolist()} at q = 0"
            )
    tcp = fk.end_effectors[ee][:3, 3]
    j1, j2, j3, j4 = fk.joints
    lower, upper = (b.copy() for b in (joint_bounds(model)))
    geometry = ScaraGeometry(
        base=j1.origin[:2].copy(),
        v1=j2.origin[:2] - j1.origin[:2],
        v2=tcp[:2] - j2.origin[:2],
        signs=(float(np.sign(j1.axis[2])), float(np.sign(j2.axis[2])), float(np.sign(j4.axis[2]))),
        z0=float(tcp[2]),
        dz=float(np.sign(j3.axis[2])),
        lower=lower,
        upper=upper,
    )
    if geometry.l1 < 1e-6 or geometry.l2 < 1e-6:
        raise IkError(f"{where}: the shoulder, elbow and tool axes must not coincide")
    if np.linalg.norm(tcp[:2] - j4.origin[:2]) > CHECK_TOL:
        raise IkError(
            f"{where}: end effector '{ee}' must lie on the tool-roll axis of '{j4.name}', "
            "so that rolling the tool doesn't move it"
        )

    # The joints must also be chained the way the closed form assumes.
    for q in ([0.7, -0.4, 0.01, 0.3], [-1.1, 1.3, 0.02, -2.0]):
        probe = np.array(q)
        reached = forward_kinematics(model, probe).end_effectors[ee][:3, 3]
        if np.linalg.norm(reached - geometry.position(probe)) > CHECK_TOL:
            raise IkError(
                f"{where}: the joints aren't chained as shoulder -> elbow -> stroke -> roll "
                f"-> '{ee}'. Use 'solver: dls' for this arm."
            )
    return geometry


class ScaraAnalytic:
    name = "scara_analytic"

    def check(self, model: RobotModel, ee: str) -> None:
        scara_geometry(model, ee)

    def solve(self, problem: IkProblem) -> SolverOutput:
        g = scara_geometry(problem.model, problem.ee)
        s1, s2, s4 = g.signs
        l1, l2 = g.l1, g.l2
        seed = problem.seed
        target = problem.target.copy()
        moved = False

        # Radial reach.
        rel = target[:2] - g.base
        r = float(np.linalg.norm(rel))
        r_min, r_max = g.reach()
        if r > r_max or r < r_min:
            if r < 1e-6:  # on the shoulder axis: no direction, use the arm's q = 0 direction
                rel = (g.v1 + g.v2) / np.linalg.norm(g.v1 + g.v2)
                r = 1.0
            rel = rel * (min(max(r, r_min), r_max) / r)
            r = float(np.linalg.norm(rel))
            target[:2] = g.base + rel
            moved = True

        # Z stroke.
        z_ends = sorted((g.z0 + g.dz * g.lower[2], g.z0 + g.dz * g.upper[2]))
        if not z_ends[0] <= target[2] <= z_ends[1]:
            target[2] = min(max(target[2], z_ends[0]), z_ends[1])
            moved = True

        # Two elbow branches; prefer the one inside the limits, then the one closest to the seed.
        cos_t2 = (r * r - l1 * l1 - l2 * l2) / (2 * l1 * l2)
        t2_abs = math.acos(min(1.0, max(-1.0, cos_t2)))
        beta = math.atan2(rel[1], rel[0])
        candidates = []
        for branch in (1.0, -1.0):
            t2 = branch * t2_abs  # elbow angle between the links
            t1 = beta - math.atan2(
                l2 * math.sin(t2), l1 + l2 * math.cos(t2)
            )  # world angle of link 1
            q1 = _wrap(s1 * (t1 - g.phi1))
            q2 = _wrap(s2 * (t2 - g.delta))
            feasible = g.lower[0] <= q1 <= g.upper[0] and g.lower[1] <= q2 <= g.upper[1]
            motion = abs(q1 - seed[0]) + abs(q2 - seed[1])
            candidates.append((not feasible, motion, q1, q2))
        candidates.sort()
        infeasible, _, q1, q2 = candidates[0]
        q1 = min(max(q1, g.lower[0]), g.upper[0])
        q2 = min(max(q2, g.lower[1]), g.upper[1])

        q3 = min(max((target[2] - g.z0) / g.dz, g.lower[2]), g.upper[2])
        q4 = min(max(_wrap(-(s1 * q1 + s2 * q2) / s4), g.lower[3]), g.upper[3])
        q = np.array([q1, q2, q3, q4])

        if infeasible:  # behind the shoulder stops: report the closest pose the limits allow
            target = g.position(q)
            moved = True
        return SolverOutput(q=q, iterations=1, target=target if moved else None)


register_solver(ScaraAnalytic())
