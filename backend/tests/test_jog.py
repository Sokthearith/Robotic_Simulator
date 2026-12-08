"""``ik.jog``: the tool by a small step in the world or tool frame (Phase 7)."""

from __future__ import annotations

import math
from dataclasses import replace
from typing import Any

import numpy as np
import pytest
from fastapi.testclient import TestClient
from pydantic import BaseModel
from test_ws_hardware import ask
from test_ws_motion import app, client, enable, motion, nothing_sent, sent, two_link  # noqa: F401

from robotic_simulator.api import schemas as s
from robotic_simulator.kinematics.fk import forward_kinematics
from robotic_simulator.kinematics.ik import IKResult
from robotic_simulator.model import RobotCatalog
from robotic_simulator.session import RobotSession


class Clock:
    def __init__(self) -> None:
        self.t = 10.0

    def __call__(self) -> float:
        return self.t


def msg(data: dict[str, Any]) -> BaseModel:
    return s.client_message_adapter.validate_python({"v": 1, **data})


def loaded(robot: str) -> tuple[RobotSession, Clock]:
    clock = Clock()
    session = RobotSession(RobotCatalog(), clock=clock)
    session.handle(msg({"type": "session.load_robot", "name": robot}))
    return session, clock


def tool(session: RobotSession) -> np.ndarray:
    assert session.model is not None and session.source is not None
    ee = session.model.end_effectors[0].name
    return forward_kinematics(session.model, session.source.read().q_cmd).end_effectors[ee]


def test_a_world_jog_moves_the_tool_by_the_step() -> None:
    session, clock = loaded("articulated")
    before = tool(session)
    replies = session.handle(msg({"type": "ik.jog", "id": "j", "dxyz": [0.01, -0.005, 0.02]}))
    result, state = replies
    assert isinstance(result, s.IkResultMessage) and result.re == "j" and result.ok
    assert isinstance(state, s.State) and any(state.qd)  # a short move, not a jump
    after = tool(session)
    assert after[:3, 3] - before[:3, 3] == pytest.approx([0.01, -0.005, 0.02], abs=1e-4)
    clock.t += 5.0
    assert session.state().q == pytest.approx(state.q_cmd)  # type: ignore[union-attr]


def test_a_tool_frame_jog_moves_along_the_tool_axes_and_turns_it() -> None:
    session, _ = loaded("articulated")
    assert session.model is not None
    session.model = replace(session.model, ik=replace(session.model.ik, orientation="full"))
    before = tool(session)
    turn = math.radians(5)
    [result, _] = session.handle(
        msg({"type": "ik.jog", "frame": "tool", "dxyz": [0, 0, 0.01], "drpy": [0, 0, turn]})
    )
    assert isinstance(result, s.IkResultMessage) and result.ok, result
    after = tool(session)
    expected = before[:3, 3] + before[:3, :3] @ np.array([0, 0, 0.01])
    assert after[:3, 3] == pytest.approx(expected, abs=1e-4)
    # Turned 5° about its own z axis.
    rel = before[:3, :3].T @ after[:3, :3]
    assert math.atan2(rel[1, 0], rel[0, 0]) == pytest.approx(turn, abs=1e-3)
    assert rel[2, 2] == pytest.approx(1.0, abs=1e-6)


def test_turning_needs_full_orientation_and_an_unreachable_jog_doesnt_move() -> None:
    session, _ = loaded("articulated")  # tool_down
    [refused] = session.handle(msg({"type": "ik.jog", "drpy": [0, 0, 0.1]}))
    assert isinstance(refused, s.ErrorMessage) and refused.code == "BAD_MESSAGE"
    session, _ = loaded("two_link_arm")
    session.handle(msg({"type": "joints.command", "q": [0.0, 0.0]}))  # stretched out
    q_cmd = session.source.read().q_cmd  # type: ignore[union-attr]
    [result, state] = session.handle(msg({"type": "ik.jog", "dxyz": [0.04, 0, 0]}))
    assert isinstance(result, s.IkResultMessage) and not result.ok
    assert isinstance(state, s.State) and state.q_cmd == list(q_cmd)


# ---------------------------------------------------------------------------
# Hardware: one target ≤ 5 mm / 5°, through the existing checks
# ---------------------------------------------------------------------------
def test_a_hardware_jog_sends_one_checked_target(app: Any, client: TestClient) -> None:  # noqa: F811
    with client.websocket_connect("/ws") as ws:
        _, device = two_link(ws, app)
        assert ask(ws, type="ik.jog", dxyz=[0.005, 0, 0])["code"] == "HW_NOT_READY"
        enable(ws)
        start = len(device.received)
        too_far = ask(ws, type="ik.jog", dxyz=[0.004, 0.004, 0])  # 5.7 mm
        assert too_far["code"] == "BAD_MESSAGE" and "5 mm" in too_far["message"]
        nothing_sent(device, start)
        reply = ask(ws, type="ik.jog", dxyz=[0, 0.005, 0])
        assert reply["type"] == "ik.result" and reply["ok"]
        moves = sent(device, "SET_POSITION", start)
        assert len(moves) == 2  # one target, both joints


def test_a_hardware_jog_outside_the_limits_sends_nothing(
    app: Any,  # noqa: F811
    client: TestClient,  # noqa: F811
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    def outside(model: Any, xyz: Any, seed: Any, ee: Any = None, target_rpy: Any = None) -> Any:
        return IKResult((3.0, 0.0), True, 0.0, 0.0, False, xyz, xyz, 1, 0.1, "test")

    monkeypatch.setattr("robotic_simulator.session.kinematics.solve_ik", outside)
    with client.websocket_connect("/ws") as ws:
        _, device = two_link(ws, app)
        enable(ws)
        start = len(device.received)
        refused = ask(ws, type="ik.jog", dxyz=[0, 0.005, 0])
        assert refused["code"] == "OUT_OF_LIMITS"
        nothing_sent(device, start)
        assert motion(device, start) == []
