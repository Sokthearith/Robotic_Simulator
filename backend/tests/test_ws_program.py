"""``motion.plan`` and ``program.*`` through the session and the WebSocket (ADR-0030).

Done when A (docs/PLAN-phase-7.md): a 6-waypoint program plays in its
planned time, a colliding one is refused before it starts, and on hardware
``program.run`` is refused with ``SIM_ONLY``.
"""

from __future__ import annotations

import time
from collections.abc import Iterator
from typing import Any

import pytest
from fastapi.testclient import TestClient
from pydantic import BaseModel
from test_program import six_waypoints
from test_ws_hardware import ask, wait_for
from test_ws_motion import _colliding_pose

from robotic_simulator.api import schemas as s
from robotic_simulator.api.app import create_app
from robotic_simulator.hardware.manager import DeviceManager
from robotic_simulator.kinematics.ik import solve_ik
from robotic_simulator.model import RobotCatalog
from robotic_simulator.motion import LAST
from robotic_simulator.session import RobotSession


class Clock:
    def __init__(self) -> None:
        self.t = 100.0

    def __call__(self) -> float:
        return self.t


@pytest.fixture
def clock() -> Clock:
    return Clock()


def session_for(clock: Clock, robot: str = "articulated") -> RobotSession:
    session = RobotSession(RobotCatalog(), clock=clock)
    session.handle(msg({"type": "session.load_robot", "name": robot}))
    return session


def msg(data: dict[str, Any]) -> BaseModel:
    return s.client_message_adapter.validate_python({"v": 1, **data})


def of(replies: list[BaseModel], kind: type) -> list[Any]:
    return [r for r in replies if isinstance(r, kind)]


def run(session: RobotSession, prog: s.ProgramJson, **extra: Any) -> list[BaseModel]:
    data = prog.model_dump(mode="json", exclude_none=True)
    return session.handle(msg({"type": "program.run", "id": "run", "program": data, **extra}))


# ---------------------------------------------------------------------------
# motion.plan
# ---------------------------------------------------------------------------
def test_motion_plan_answers_the_plan_and_its_analysis(clock: Clock) -> None:
    session = session_for(clock)
    model = session.model
    assert model is not None
    q = [0.3, 0.1, -0.1, 0.0, 0.0, 0.0]
    [planned] = session.handle(msg({"type": "motion.plan", "id": "p", "q": q, "speed": 0.5}))
    assert isinstance(planned, s.MotionPlanned) and planned.re == "p"
    assert planned.ok and planned.move == "joint" and planned.duration > 0
    assert planned.analysis is not None and planned.analysis.csv == "/api/motion/last.csv"
    assert planned.analysis.duration == planned.duration
    assert LAST.get() is not None and LAST.get().count("\n") > 10  # type: ignore[union-attr]
    assert not session.moving  # planned, not played


def test_a_linear_plan_that_fails_says_why_and_how_far(clock: Clock) -> None:
    session = session_for(clock, "two_link_arm")
    model = session.model
    assert model is not None
    # Across the base: the tool can't come within 0.05 m of the axis.
    r0 = solve_ik(model, (0.35, 0.2, 0.15), model.home)
    r1 = solve_ik(model, (-0.35, -0.2, 0.15), r0.q)
    data = {"type": "motion.plan", "q": list(r1.q), "start": list(r0.q), "move": "linear"}
    [planned] = session.handle(msg(data))
    assert isinstance(planned, s.MotionPlanned) and not planned.ok
    assert planned.duration == 0.0 and planned.reason and planned.done is not None
    assert 0 < planned.done < 0.81 and planned.analysis is None


def test_motion_plan_reports_a_collision_on_the_way(clock: Clock) -> None:
    session = session_for(clock)
    [planned] = session.handle(msg({"type": "motion.plan", "q": _colliding_pose()}))
    assert isinstance(planned, s.MotionPlanned) and planned.ok
    assert planned.collision is not None and 0 < planned.collision.t <= planned.duration


# ---------------------------------------------------------------------------
# program.check / program.run / program.stop
# ---------------------------------------------------------------------------
def test_a_six_waypoint_program_plays_in_its_planned_time(clock: Clock) -> None:
    session = session_for(clock)
    prog = six_waypoints()
    [checked] = session.handle(
        msg({"type": "program.check", "program": prog.model_dump(mode="json")})
    )
    assert isinstance(checked, s.ProgramChecked) and checked.ok and len(checked.segments) == 6
    replies = run(session, prog)
    [started] = of(replies, s.ProgramChecked)
    assert started.duration == pytest.approx(checked.duration)
    assert of(replies, s.State) and session.busy()
    duration = started.duration
    progress: list[s.ProgramProgress] = []
    t0 = clock.t
    while clock.t - t0 < duration - 0.02:
        clock.t += 1 / 60
        session.state()
        events = session.drain_events()
        assert not of(events, s.ProgramDone)
        progress += of(events, s.ProgramProgress)
    # ≤ 10 per second, every segment seen in order.
    assert len(progress) <= duration * 10 + 1
    assert [p.segment for p in progress] == sorted(p.segment for p in progress)
    assert {p.segment for p in progress} == set(range(6))
    clock.t = t0 + duration
    [done] = of(session.drain_events(), s.ProgramDone)
    assert done.reason == "finished" and done.t == pytest.approx(duration, abs=1e-4)
    assert done.analysis is not None and done.analysis.duration == pytest.approx(duration)
    state = session.state()
    assert state is not None and not any(state.qd)
    assert state.q == pytest.approx(prog.waypoints[-1].q, abs=1e-9)
    assert not session.busy()


def test_a_colliding_program_is_refused_before_it_starts(clock: Clock) -> None:
    session = session_for(clock)
    model = session.model
    assert model is not None
    prog = six_waypoints().model_copy(
        update={"waypoints": [s.Waypoint(q=list(model.home)), s.Waypoint(q=_colliding_pose())]}
    )
    [checked] = session.handle(
        msg({"type": "program.check", "program": prog.model_dump(mode="json")})
    )
    assert isinstance(checked, s.ProgramChecked) and not checked.ok
    assert checked.collision is not None and checked.collision.segment == 1
    before = session.state()
    [refused] = run(session, prog)
    assert isinstance(refused, s.ErrorMessage) and refused.code == "COLLISION"
    assert isinstance(refused.details, dict) and refused.details["segment"] == 1
    assert refused.details["t"] == checked.collision.t and refused.details["pairs"]
    assert not session.busy() and not session.moving
    assert session.state().q_cmd == before.q_cmd  # type: ignore[union-attr]


def test_program_run_in_hardware_mode_is_sim_only(clock: Clock) -> None:
    session = session_for(clock)
    session.hardware_check = lambda: None
    session.handle(msg({"type": "session.set_mode", "mode": "hardware"}))
    [refused] = run(session, six_waypoints())
    assert isinstance(refused, s.ErrorMessage) and refused.code == "SIM_ONLY"
    assert refused.hint == "Switch to Simulate to play the program"
    # Checking (no motion) still works.
    data = six_waypoints().model_dump(mode="json")
    [checked] = session.handle(msg({"type": "program.check", "program": data}))
    assert isinstance(checked, s.ProgramChecked) and checked.ok


def test_program_stop_stops_at_the_current_sample(clock: Clock) -> None:
    session = session_for(clock)
    run(session, six_waypoints())
    clock.t += 1.0
    here = session.state()
    replies = session.handle(msg({"type": "program.stop", "id": "stop"}))
    [done] = of(replies, s.ProgramDone)
    assert (done.re, done.reason, done.t) == ("stop", "stopped", pytest.approx(1.0))
    assert not session.busy()
    clock.t += 1.0
    state = session.state()
    assert state is not None and state.q == pytest.approx(here.q) and not any(state.qd)  # type: ignore[union-attr]
    assert state.q_cmd == pytest.approx(state.q)
    [again] = session.handle(msg({"type": "program.stop"}))
    assert isinstance(again, s.ProgramDone) and again.message == "no program is playing"


def test_another_command_ends_the_program(clock: Clock) -> None:
    session = session_for(clock)
    run(session, six_waypoints())
    clock.t += 0.5
    replies = session.handle(msg({"type": "joints.home"}))
    [done] = of(replies, s.ProgramDone)
    assert done.reason == "stopped" and "joints.home" in (done.message or "")
    assert not session.busy() and session.drain_events() == []


def test_a_new_run_ends_the_playing_program_first(clock: Clock) -> None:
    session = session_for(clock)
    run(session, six_waypoints())
    clock.t += 0.5
    done, checked, *_ = run(session, six_waypoints())
    assert isinstance(done, s.ProgramDone) and done.reason == "stopped"
    assert isinstance(checked, s.ProgramChecked) and checked.ok and session.busy()


def test_a_looping_program_starts_again_from_the_first_waypoint(clock: Clock) -> None:
    session = session_for(clock)
    [started, *_] = run(session, six_waypoints(), loop=True, playback=2.0)
    assert isinstance(started, s.ProgramChecked)
    clock.t += started.duration / 2 + 0.3  # playback 2: past the end of the first pass
    session.state()
    events = session.drain_events()
    assert not of(events, s.ProgramDone)
    [p] = of(events, s.ProgramProgress)
    assert p.cycle == 1 and session.busy()
    replies = session.handle(msg({"type": "program.stop"}))
    assert of(replies, s.ProgramDone)[0].reason == "stopped"


def test_a_program_for_another_robot_is_a_bad_message(clock: Clock) -> None:
    session = session_for(clock, "two_link_arm")
    [refused] = run(session, six_waypoints())
    assert isinstance(refused, s.ErrorMessage) and refused.code == "BAD_MESSAGE"
    assert "articulated" in refused.message


# ---------------------------------------------------------------------------
# Over the WebSocket, in real time, and the CSV
# ---------------------------------------------------------------------------
@pytest.fixture
def client() -> Iterator[TestClient]:
    with TestClient(create_app(web_dir=None, hardware=DeviceManager())) as c:
        yield c


def test_a_program_plays_over_the_websocket_and_its_csv_downloads(client: TestClient) -> None:
    prog = {
        "schema": "program/0.1",
        "robot": "two_link_arm",
        "joint_order": ["shoulder", "elbow"],
        "waypoints": [{"q": [0.4, 0.3]}, {"q": [0.2, -0.2], "dwell": 0.2, "profile": "quintic"}],
    }
    with client.websocket_connect("/ws") as ws:
        ask(ws, type="session.load_robot", name="two_link_arm")
        checked = ask(ws, type="program.run", program=prog)
        assert checked["type"] == "program.checked" and checked["ok"]
        start = time.monotonic()
        done = wait_for(ws, "program.done", timeout=checked["duration"] + 2.0)
        took = time.monotonic() - start
        assert done["reason"] == "finished" and done["analysis"]["series"]
        assert took == pytest.approx(checked["duration"], abs=0.25)
    response = client.get("/api/motion/last.csv")
    assert response.status_code == 200 and response.headers["content-type"].startswith("text/csv")
    assert "shoulder_speed" in response.text


def test_no_csv_before_any_move(client: TestClient) -> None:
    LAST.clear()
    assert client.get("/api/motion/last.csv").status_code == 404
