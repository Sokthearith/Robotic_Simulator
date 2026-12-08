"""motion/program.py and SimulatedJoints.play: programs as one timeline (ADR-0030)."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from test_ws_motion import _colliding_pose

from robotic_simulator.api import schemas as s
from robotic_simulator.joints import SimulatedJoints
from robotic_simulator.model import RobotCatalog
from robotic_simulator.motion import (
    ProgramError,
    analyse,
    dump_program,
    first_collision,
    joint_move,
    load_program,
    plan_program,
)

CATALOG = RobotCatalog()
SCHEMA = Path(__file__).resolve().parents[2] / "docs" / "schema" / "program-0.1.json"


def program(robot: str, waypoints: list[dict[str, Any]], **extra: Any) -> s.ProgramJson:
    model = CATALOG.load(robot)
    return s.ProgramJson.model_validate(
        {
            "schema": "program/0.1",
            "robot": robot,
            "joint_order": list(model.joint_order),
            "waypoints": waypoints,
            **extra,
        }
    )


def six_waypoints() -> s.ProgramJson:
    """Six poses near home on the articulated arm: joint and linear, speeds, dwells, profiles."""
    model = CATALOG.load("articulated")
    home = np.array(model.home)
    offsets = [
        [0.3, 0.1, -0.1, 0, 0, 0],
        [0.3, 0.15, -0.1, 0, 0, 0],
        [-0.2, 0.1, 0.0, 0.2, 0, 0.3],
        [-0.2, 0.0, 0.1, 0.2, 0.1, 0.3],
        [0.0, 0.05, 0.05, 0, 0, 0],
        [0, 0, 0, 0, 0, 0],
    ]
    moves = ["joint", "linear", "joint", "linear", "joint", "joint"]
    return program(
        "articulated",
        [
            {
                "q": list(home + o),
                "move": mv,
                "speed": [1.0, 0.5, 0.8, 0.3, 1.0, 0.6][i],
                "dwell": [0.0, 0.5, 0.0, 0.2, 0.0, 0.3][i],
                "profile": ["trapezoid", "quintic"][i % 2],
                "name": f"p{i + 1}",
            }
            for i, (o, mv) in enumerate(zip(offsets, moves, strict=True))
        ],
    )


def test_a_program_is_one_timeline_of_its_segments() -> None:
    model = CATALOG.load("articulated")
    prog = six_waypoints()
    planned = plan_program(model, prog, model.home)
    assert planned.ok, planned.reason
    segs = planned.segments
    assert [x.index for x in segs] == list(range(6))
    assert [x.move for x in segs] == [w.move for w in prog.waypoints]
    t = 0.0
    for seg, wp in zip(segs, prog.waypoints, strict=True):
        assert seg.start == pytest.approx(t) and seg.dwell == wp.dwell
        t += seg.duration + seg.dwell
    assert planned.duration == pytest.approx(t)
    assert planned.plan is not None and np.all(np.diff(planned.plan.t) > 0)
    # The joint segments end exactly on their waypoint; the robot rests during a dwell.
    assert planned.plan.end == pytest.approx(prog.waypoints[-1].q, abs=1e-12)
    q, qd = planned.plan.sample(segs[1].start + segs[1].duration + 0.25)
    assert np.allclose(qd, 0) and planned.segment_at(segs[1].start + segs[1].duration + 0.25) == 1
    assert first_collision(model, planned.plan) is None


def test_a_program_for_another_robot_or_other_joints_is_refused() -> None:
    model = CATALOG.load("articulated")
    with pytest.raises(ProgramError, match="for the robot 'scara'"):
        plan_program(model, program("scara", [{"q": [0, 0, 0, 0]}]), model.home)
    other = six_waypoints().model_copy(update={"joint_order": list("abcdef")})
    with pytest.raises(ProgramError, match="joints"):
        plan_program(model, other, model.home)
    short = program("articulated", [{"q": [0.0, 0.0]}])
    with pytest.raises(ProgramError, match="waypoint 1 has 2 joint values"):
        plan_program(model, short, model.home)


def test_a_waypoint_outside_the_limits_or_out_of_line_reach_says_which() -> None:
    model = CATALOG.load("articulated")
    bad = program("articulated", [{"q": list(model.home)}, {"q": [3.5, 0, 0, 0, 0, 0]}])
    planned = plan_program(model, bad, model.home)
    assert not planned.ok and planned.segment == 1
    assert planned.reason is not None and "waypoint 2" in planned.reason
    assert "outside its limits" in planned.reason


def test_a_colliding_program_is_found_with_its_time_and_segment() -> None:
    model = CATALOG.load("articulated")
    pose = _colliding_pose()
    prog = program("articulated", [{"q": list(model.home), "dwell": 0.5}, {"q": pose}])
    planned = plan_program(model, prog, model.home)
    assert planned.ok and planned.plan is not None
    hit = first_collision(model, planned.plan)
    assert hit is not None and hit.pairs
    assert planned.segments[1].start < hit.t <= planned.duration
    assert planned.segment_at(hit.t) == 1


def test_save_and_load_give_the_same_program() -> None:
    prog = six_waypoints()
    text = dump_program(prog)
    data = json.loads(text)
    assert data["schema"] == "program/0.1" and "schema_" not in data
    assert load_program(text) == prog
    # Every field of the file is one the committed JSON Schema knows.
    known = json.loads(SCHEMA.read_text())
    assert set(data) <= set(known["properties"])
    with pytest.raises(ValueError):
        load_program(text.replace("program/0.1", "program/0.2"))


# ---------------------------------------------------------------------------
# SimulatedJoints.play
# ---------------------------------------------------------------------------
class Clock:
    def __init__(self) -> None:
        self.t = 50.0

    def __call__(self) -> float:
        return self.t


def test_simulated_joints_play_a_plan_in_its_time() -> None:
    model = CATALOG.load("two_link_arm")
    clock = Clock()
    joints = SimulatedJoints(model, clock=clock, q0=[0.0, 0.0])
    plan = joint_move(model, [0.0, 0.0], [1.0, -0.5])
    joints.play(plan, rate=0.5)
    assert joints.playing is plan
    clock.t += plan.duration  # half speed: half way in time
    state = joints.read()
    q, qd = plan.sample(plan.duration / 2)
    assert state.q == pytest.approx(tuple(q)) and state.qd == pytest.approx(tuple(qd * 0.5))
    assert state.q_cmd == (1.0, -0.5) and state.moving
    clock.t += plan.duration - 1e-6
    assert joints.playing is plan
    clock.t += 2e-6
    assert joints.playing is None
    state = joints.read()
    assert state.q == (1.0, -0.5) and not state.moving


def test_a_command_or_stop_ends_the_plan_where_the_joints_are() -> None:
    model = CATALOG.load("two_link_arm")
    clock = Clock()
    joints = SimulatedJoints(model, clock=clock, q0=[0.0, 0.0])
    plan = joint_move(model, [0.0, 0.0], [1.0, -0.5])
    joints.play(plan)
    clock.t += plan.duration / 3
    here = joints.read().q
    joints.stop()
    assert joints.playing is None
    clock.t += 1.0
    assert joints.read().q == pytest.approx(here) and not joints.read().moving
    joints.play(plan)
    clock.t += plan.duration / 2
    mid = joints.read().q
    joints.command([0.0, 0.0])
    assert joints.playing is None and joints.read().q == pytest.approx(mid)


def test_the_analysis_has_the_charts_and_every_sample_in_the_csv() -> None:
    model = CATALOG.load("articulated")
    planned = plan_program(model, six_waypoints(), model.home)
    assert planned.plan is not None
    a = analyse(model, planned.plan)
    names = list(model.joint_order)
    assert [x.name for x in a.series] == [*names, *(f"{n} speed" for n in names), "tool speed"]
    assert all(len(x.t) <= 2000 and len(x.t) == len(x.y) for x in a.series)
    assert a.duration == planned.duration
    assert a.peak_joint_speeds == pytest.approx(np.abs(planned.plan.qd).max(axis=0).tolist())
    assert a.path_length > 0 and a.peak_tool_speed > 0
    rows = [r for r in a.csv.splitlines() if not r.startswith("#")]
    assert rows[0].split(",")[:2] == ["t", names[0]] and rows[0].endswith("tool_speed")
    assert len(rows) - 1 == len(planned.plan.t)
