"""What a planned or played move does: the charts and the CSV of the last move.

``analyse`` takes a ``Plan`` and returns each joint's position and speed, the
tool's position and speed (FK at every sample), the path length, the peak
speeds, the chart series (at most ``MAX_POINTS`` points each) and the CSV
text (every sample). ``LAST`` keeps the last move this backend planned or
played, for ``GET /api/motion/last.csv``. SI units.
"""

from __future__ import annotations

import io
import threading
from dataclasses import dataclass

import numpy as np

from robotic_simulator.kinematics.fk import forward_kinematics
from robotic_simulator.model.robot import RobotModel
from robotic_simulator.motion.plan import Plan

MAX_POINTS = 2000
"""Points per chart series (the CSV keeps every sample)."""
CSV_URL = "/api/motion/last.csv"


@dataclass(frozen=True)
class Series:
    name: str
    unit: str
    t: list[float]
    y: list[float]


@dataclass(frozen=True)
class Analysis:
    duration: float
    path_length: float
    """m along the tool's path."""
    peak_tool_speed: float
    peak_joint_speeds: list[float]
    series: list[Series]
    tool: np.ndarray
    """(N, 3) the tool's position at each sample."""
    tool_speed: np.ndarray
    """(N,)"""
    csv: str


def _decimate(n: int) -> np.ndarray:
    if n <= MAX_POINTS:
        return np.arange(n)
    return np.unique(np.linspace(0, n - 1, MAX_POINTS).round().astype(int))


def analyse(model: RobotModel, plan: Plan, ee: str | None = None) -> Analysis:
    """The analysis of ``plan`` for end effector ``ee`` (default: the first)."""
    names = [e.name for e in model.end_effectors]
    ee = ee or (names[0] if names else None)
    n = len(plan.t)
    if ee is not None:
        tool = np.array([forward_kinematics(model, q).end_effectors[ee][:3, 3] for q in plan.q])
    else:
        tool = np.zeros((n, 3))
    steps = np.linalg.norm(np.diff(tool, axis=0), axis=1)
    if n > 1:
        tool_speed = np.linalg.norm(np.gradient(tool, plan.t, axis=0), axis=1)
    else:
        tool_speed = np.zeros(1)
    joints = model.moving_joints
    units = ["m" if j.type == "prismatic" else "rad" for j in joints]
    keep = _decimate(n)
    tk = [round(float(v), 6) for v in plan.t[keep]]
    series: list[Series] = []
    for k, (joint, unit) in enumerate(zip(joints, units, strict=True)):
        series.append(Series(joint.name, unit, tk, [float(v) for v in plan.q[keep, k]]))
    for k, (joint, unit) in enumerate(zip(joints, units, strict=True)):
        series.append(
            Series(f"{joint.name} speed", f"{unit}/s", tk, [float(v) for v in plan.qd[keep, k]])
        )
    series.append(Series("tool speed", "m/s", tk, [float(v) for v in tool_speed[keep]]))
    return Analysis(
        duration=plan.duration,
        path_length=float(steps.sum()),
        peak_tool_speed=float(tool_speed.max()),
        peak_joint_speeds=[float(v) for v in np.abs(plan.qd).max(axis=0)],
        series=series,
        tool=tool,
        tool_speed=tool_speed,
        csv=_csv(model, plan, ee, tool, tool_speed),
    )


def _csv(
    model: RobotModel, plan: Plan, ee: str | None, tool: np.ndarray, tool_speed: np.ndarray
) -> str:
    names = list(model.joint_order)
    out = io.StringIO()
    out.write(f"# robot: {model.name}\n# tool: {ee or '-'}\n")
    out.write("# units: s, rad or m, rad/s or m/s, m, m/s\n")
    header = ["t", *names, *(f"{n}_speed" for n in names), "x", "y", "z", "tool_speed"]
    out.write(",".join(header) + "\n")
    rows = np.column_stack([plan.t, plan.q, plan.qd, tool, tool_speed])
    for row in rows:
        out.write(",".join(f"{v:.6g}" for v in row) + "\n")
    return out.getvalue()


class LastMove:
    """The CSV of the last move this backend planned or played (thread-safe)."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._csv: str | None = None

    def set(self, csv: str) -> None:
        with self._lock:
            self._csv = csv

    def get(self) -> str | None:
        with self._lock:
            return self._csv

    def clear(self) -> None:
        with self._lock:
            self._csv = None


LAST = LastMove()
