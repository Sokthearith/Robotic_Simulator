"""Programs: waypoints played as one timeline (``program/0.1``, ADR-0030).

``plan_program`` turns a ``ProgramJson`` into one ``Plan``: from where the
robot is to the first waypoint, then from each waypoint to the next, each
segment a joint or linear move at its speed and profile, then its dwell.
``check_program`` first makes sure the program is for this robot (name and
joint names) and that every waypoint is inside the joint limits.
``first_collision`` checks the whole plan (SAFETY.md rule 7).

``load_program`` / ``dump_program`` read and write the JSON file.
Pure functions; SI units.
"""

from __future__ import annotations

import json
from collections.abc import Sequence
from dataclasses import dataclass

from robotic_simulator.api.schemas import MoveKind, ProgramJson
from robotic_simulator.collision import CollisionPair, first_collision_along
from robotic_simulator.model.robot import RobotModel
from robotic_simulator.motion.plan import (
    LinearFailure,
    Plan,
    collision_samples,
    concat,
    hold,
    joint_move,
    linear_move,
)


class ProgramError(ValueError):
    """The program doesn't fit this robot (another robot, other joints)."""


@dataclass(frozen=True)
class Segment:
    index: int
    """The waypoint this segment goes to (0-based)."""
    move: MoveKind
    start: float
    """s from the program's start."""
    duration: float
    """s of motion, without the dwell."""
    dwell: float


@dataclass(frozen=True)
class ProgramPlan:
    """A planned program, or why it can't be (``reason``, at ``segment``)."""

    plan: Plan | None
    segments: tuple[Segment, ...]
    reason: str | None = None
    segment: int | None = None

    @property
    def ok(self) -> bool:
        return self.plan is not None

    @property
    def duration(self) -> float:
        return self.plan.duration if self.plan is not None else 0.0

    def segment_at(self, t: float) -> int:
        """The waypoint whose segment (dwell included) is playing at ``t``."""
        for seg in self.segments:
            if t < seg.start + seg.duration + seg.dwell:
                return seg.index
        return self.segments[-1].index if self.segments else 0


@dataclass(frozen=True)
class PlanCollision:
    t: float
    """s from the plan's start."""
    pairs: tuple[CollisionPair, ...]


def check_program(model: RobotModel, program: ProgramJson) -> None:
    """Raise ``ProgramError`` unless the program is for this robot and its joints."""
    if program.robot != model.name:
        raise ProgramError(f"this program is for the robot '{program.robot}', not '{model.name}'")
    if list(program.joint_order) != list(model.joint_order):
        raise ProgramError(
            f"this program's joints ({', '.join(program.joint_order)}) aren't "
            f"'{model.name}''s ({', '.join(model.joint_order)})"
        )
    n = len(model.joint_order)
    for i, wp in enumerate(program.waypoints):
        if len(wp.q) != n:
            raise ProgramError(f"waypoint {i + 1} has {len(wp.q)} joint values, expected {n}")
    if program.ee is not None and program.ee not in [e.name for e in model.end_effectors]:
        raise ProgramError(f"'{model.name}' has no end effector '{program.ee}'")


def _outside_limits(model: RobotModel, q: Sequence[float]) -> str | None:
    for joint, value in zip(model.moving_joints, q, strict=True):
        lo, hi = joint.limits.lower, joint.limits.upper
        if (lo is not None and value < lo - 1e-12) or (hi is not None and value > hi + 1e-12):
            unit = "m" if joint.type == "prismatic" else "rad"
            return (
                f"{joint.name} {value:.6g} {unit} is outside its limits "
                f"[{'-inf' if lo is None else f'{lo:.6g}'}, {'inf' if hi is None else f'{hi:.6g}'}]"
            )
    return None


def plan_program(model: RobotModel, program: ProgramJson, start: Sequence[float]) -> ProgramPlan:
    """The program from ``start`` (where the robot is) as one timeline."""
    check_program(model, program)
    plans: list[Plan] = []
    segments: list[Segment] = []
    here = tuple(float(v) for v in start)
    t = 0.0
    for i, wp in enumerate(program.waypoints):
        label = f"waypoint {i + 1}" + (f" ('{wp.name}')" if wp.name else "")
        if (why := _outside_limits(model, wp.q)) is not None:
            return ProgramPlan(None, (), f"{label}: {why}", i)
        if wp.move == "linear":
            move = linear_move(model, here, wp.q, program.ee, wp.speed, wp.profile)
            if isinstance(move, LinearFailure):
                return ProgramPlan(None, (), f"{label}: {move.reason}", i)
        else:
            move = joint_move(model, here, wp.q, wp.speed, wp.profile)
        plans.append(move)
        segments.append(Segment(i, wp.move, t, move.duration, wp.dwell))
        if wp.dwell > 0:
            plans.append(hold(move.end, wp.dwell))
        t += move.duration + wp.dwell
        here = move.end
    return ProgramPlan(concat(plans), tuple(segments))


def first_collision(model: RobotModel, plan: Plan) -> PlanCollision | None:
    """The first contact along ``plan`` (contacts already there at its start don't count)."""
    t, qs = collision_samples(model, plan)
    hit = first_collision_along(model, qs, t, ignore_start=True)
    return None if hit is None else PlanCollision(float(hit.at), hit.pairs)


def load_program(text: str) -> ProgramJson:
    """A ``program/0.1`` JSON file (pydantic's ``ValidationError`` when it isn't one)."""
    return ProgramJson.model_validate(json.loads(text))


def dump_program(program: ProgramJson) -> str:
    return json.dumps(program.model_dump(mode="json", exclude_none=True), indent=2) + "\n"
