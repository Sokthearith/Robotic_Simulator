"""RobotSession: message handling without a network, with fake kinematics."""

from __future__ import annotations

import math
from dataclasses import replace
from pathlib import Path

import pytest
from fakes import FakeKinematics
from pydantic import BaseModel

from robotic_simulator.api import schemas as s
from robotic_simulator.model import RobotCatalog
from robotic_simulator.session import KinematicsUnavailable, RobotSession

ROBOTS = Path(__file__).resolve().parents[2] / "robots"


class Clock:
    def __init__(self) -> None:
        self.t = 100.0

    def __call__(self) -> float:
        return self.t


@pytest.fixture
def clock() -> Clock:
    return Clock()


@pytest.fixture
def kin() -> FakeKinematics:
    return FakeKinematics()


@pytest.fixture
def session(clock: Clock, kin: FakeKinematics) -> RobotSession:
    return RobotSession(RobotCatalog(ROBOTS), kinematics=kin, clock=clock)


def msg(data: dict) -> BaseModel:
    return s.client_message_adapter.validate_python({"v": 1, **data})


def one(replies: list[BaseModel], kind: type) -> BaseModel:
    found = [r for r in replies if isinstance(r, kind)]
    assert len(found) == 1, replies
    return found[0]


def load(session: RobotSession, name: str = "two_link_arm") -> list[BaseModel]:
    return session.handle(msg({"type": "session.load_robot", "id": "load", "name": name}))


def test_hello_gets_a_welcome_with_the_session_id(session: RobotSession) -> None:
    [welcome] = session.handle(
        msg({"type": "session.hello", "id": "h", "client": "web", "version": "0"})
    )
    assert isinstance(welcome, s.SessionWelcome)
    assert welcome.re == "h"
    assert welcome.session_id == session.id
    assert welcome.api_versions == [1]


@pytest.mark.parametrize(
    "data",
    [
        {"type": "joints.command", "q": [0, 0]},
        {"type": "joints.home"},
        {"type": "ik.solve", "target": {"xyz": [0.3, 0, 0.1]}},
        {"type": "fk.compute", "q": [0, 0]},
    ],
)
def test_commands_before_a_robot_is_loaded_are_refused(session: RobotSession, data) -> None:
    [err] = session.handle(msg({**data, "id": "x"}))
    assert isinstance(err, s.ErrorMessage)
    assert (err.code, err.re) == ("NO_ROBOT", "x")
    assert session.state() is None


def test_loading_a_robot_replies_and_sends_the_home_state(session: RobotSession) -> None:
    loaded, state = load(session)
    assert isinstance(loaded, s.SessionRobotLoaded)
    assert loaded.re == "load"
    assert loaded.joint_order == ["shoulder", "elbow"]
    assert loaded.home == pytest.approx([0.0, math.radians(45)])
    assert loaded.end_effectors == ["tip"]
    assert isinstance(state, s.State)
    assert state.q == state.q_cmd == loaded.home
    assert state.qd == [0.0, 0.0]
    assert (state.mode, state.source) == ("simulation", "simulated")
    assert state.ee == {"tip": pytest.approx((math.radians(45), 0.0, 0.0))}


def test_unknown_robot_suggests_a_name(session: RobotSession) -> None:
    [err] = load(session, "scra")
    assert isinstance(err, s.ErrorMessage)
    assert err.code == "ROBOT_NOT_FOUND"
    assert "did you mean 'scara'" in err.message
    assert "scara" in (err.details or [])
    assert session.model is None


def test_invalid_robot_lists_its_problems(tmp_path: Path, clock: Clock) -> None:
    (tmp_path / "broken.yaml").write_text("schema: robot-description/0.1\nname: broken\n")
    session = RobotSession(RobotCatalog(tmp_path), kinematics=FakeKinematics(), clock=clock)
    [err] = load(session, "broken")
    assert isinstance(err, s.ErrorMessage)
    assert err.code == "ROBOT_INVALID"
    assert err.details and all("broken.yaml" in d for d in err.details)


def test_joint_commands_move_at_the_velocity_limit(session: RobotSession, clock: Clock) -> None:
    load(session)
    target = [math.radians(60), math.radians(45)]
    [state] = session.handle(msg({"type": "joints.command", "q": target}))
    assert isinstance(state, s.State)
    assert state.q_cmd == pytest.approx(target)
    assert state.qd[0] == pytest.approx(math.radians(120))  # the shoulder's limit
    assert session.moving
    clock.t += 0.25
    assert session.state().q[0] == pytest.approx(math.radians(30))
    clock.t += 0.25
    assert session.state().q == pytest.approx(target)
    assert not session.moving


def test_joint_commands_are_clamped(session: RobotSession) -> None:
    load(session)
    [state] = session.handle(msg({"type": "joints.command", "q": [9.0, -9.0]}))
    lim = math.radians(150)
    assert state.q_cmd == pytest.approx([lim, -lim])


def test_wrong_joint_count_is_a_bad_message(session: RobotSession) -> None:
    load(session)
    [err] = session.handle(msg({"type": "joints.command", "id": "j", "q": [0.0]}))
    assert isinstance(err, s.ErrorMessage)
    assert (err.code, err.re) == ("BAD_MESSAGE", "j")
    assert "shoulder, elbow" in (err.hint or "")


def test_home_goes_back_to_the_home_pose(session: RobotSession, clock: Clock) -> None:
    load(session)
    session.handle(msg({"type": "joints.command", "q": [1.0, 1.0]}))
    clock.t += 10
    [state] = session.handle(msg({"type": "joints.home"}))
    assert state.q_cmd == pytest.approx([0.0, math.radians(45)])


def test_ik_solve_applies_the_solution(session: RobotSession, kin: FakeKinematics) -> None:
    load(session)
    kin.ik_q = (0.5, -0.5)
    result, state = session.handle(
        msg({"type": "ik.solve", "id": "ik", "target": {"xyz": [0.3, 0.2, 0.15]}})
    )
    assert isinstance(result, s.IkResultMessage)
    assert (result.re, result.ok, result.ee, result.solver) == ("ik", True, "tip", "fake")
    assert result.q == [0.5, -0.5]
    assert result.requested == (0.3, 0.2, 0.15)
    assert isinstance(state, s.State)
    assert state.q_cmd == [0.5, -0.5]


def test_ik_seeds_from_the_last_command(session: RobotSession, kin: FakeKinematics) -> None:
    load(session)
    session.handle(msg({"type": "joints.command", "q": [0.7, 0.1]}))
    session.handle(msg({"type": "ik.solve", "target": {"xyz": [0.3, 0.2, 0.15]}}))
    assert kin.seeds == [(0.7, 0.1)]  # the commanded pose, even mid-move


def test_ik_without_apply_does_not_move(session: RobotSession, kin: FakeKinematics) -> None:
    load(session)
    kin.ik_q = (0.5, -0.5)
    [result] = session.handle(
        msg({"type": "ik.solve", "target": {"xyz": [0.3, 0.2, 0.15]}, "apply": False})
    )
    assert isinstance(result, s.IkResultMessage)
    assert session.state().q_cmd == pytest.approx([0.0, math.radians(45)])


def test_unreachable_ik_still_moves_to_the_closest_pose(
    session: RobotSession, kin: FakeKinematics
) -> None:
    load(session)
    kin.ik_q, kin.ik_ok = (1.0, 0.0), False
    result, state = session.handle(msg({"type": "ik.solve", "target": {"xyz": [9, 9, 9]}}))
    assert result.ok is False
    assert state.q_cmd == [1.0, 0.0]


def test_ik_unknown_end_effector(session: RobotSession) -> None:
    load(session)
    [err] = session.handle(msg({"type": "ik.solve", "ee": "tipp", "target": {"xyz": [0, 0, 0]}}))
    assert err.code == "BAD_MESSAGE"
    assert "did you mean 'tip'" in err.message


def test_rpy_needs_full_orientation(session: RobotSession) -> None:
    load(session)  # two_link_arm: orientation none
    [err] = session.handle(
        msg({"type": "ik.solve", "target": {"xyz": [0, 0, 0], "rpy": [0, 0, 0]}})
    )
    assert err.code == "BAD_MESSAGE"
    assert "rpy" in err.message


def test_rpy_is_passed_to_the_solver(session: RobotSession, kin: FakeKinematics) -> None:
    load(session)
    session.model = replace(session.model, ik=replace(session.model.ik, orientation="full"))
    session.handle(msg({"type": "ik.solve", "target": {"xyz": [0, 0, 0], "rpy": [0.1, 0, 0]}}))
    assert kin.rpys == [(0.1, 0.0, 0.0)]


def test_ik_unavailable(session: RobotSession, kin: FakeKinematics) -> None:
    def unavailable(*_args, **_kw):
        raise KinematicsUnavailable("inverse kinematics is not available yet")

    kin.solve_ik = unavailable  # type: ignore[method-assign]
    load(session)
    [err] = session.handle(msg({"type": "ik.solve", "id": "u", "target": {"xyz": [0, 0, 0]}}))
    assert (err.code, err.re) == ("IK_UNAVAILABLE", "u")


def test_fk_compute_does_not_move_the_robot(session: RobotSession) -> None:
    load(session)
    [res] = session.handle(msg({"type": "fk.compute", "id": "f", "q": [0.25, 0.5]}))
    assert isinstance(res, s.FkResultMessage)
    assert res.re == "f"
    assert res.ee["tip"][3] == pytest.approx(0.75)
    assert set(res.links) == {"base", "upper_link", "fore_link"}
    assert session.state().q_cmd == pytest.approx([0.0, math.radians(45)])


def test_hardware_mode_needs_a_device(session: RobotSession) -> None:
    [err] = session.handle(msg({"type": "session.set_mode", "mode": "hardware"}))
    assert err.code == "HW_NOT_CONNECTED"
    [ok] = session.handle(msg({"type": "session.set_mode", "id": "m", "mode": "simulation"}))
    assert isinstance(ok, s.SessionMode)
    assert (ok.re, ok.mode) == ("m", "simulation")


def test_two_sessions_do_not_share_state(clock: Clock) -> None:
    a = RobotSession(RobotCatalog(ROBOTS), kinematics=FakeKinematics(), clock=clock)
    b = RobotSession(RobotCatalog(ROBOTS), kinematics=FakeKinematics(), clock=clock)
    load(a, "two_link_arm")
    load(b, "scara")
    a.handle(msg({"type": "joints.command", "q": [1.0, 1.0]}))
    clock.t += 10
    assert a.state().q == pytest.approx([1.0, 1.0])
    assert b.model is not None and b.model.name == "scara"
    assert b.state().q == pytest.approx(list(b.model.home))
    assert a.id != b.id
