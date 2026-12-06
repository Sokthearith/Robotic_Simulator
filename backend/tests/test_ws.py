"""WS /ws: parsing, errors, the state stream and per-connection sessions."""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest
from fakes import FakeKinematics
from fastapi import FastAPI
from fastapi.testclient import TestClient

from robotic_simulator.api.app import create_app
from robotic_simulator.api.ws import create_ws_router
from robotic_simulator.model import RobotCatalog
from robotic_simulator.session import RobotSession

ROBOTS = Path(__file__).resolve().parents[2] / "robots"


@pytest.fixture
def client() -> TestClient:
    """The /ws router with fake kinematics, so these tests don't depend on solvers."""
    app = FastAPI()
    app.include_router(
        create_ws_router(
            RobotCatalog(ROBOTS),
            session_factory=lambda cat: RobotSession(cat, kinematics=FakeKinematics()),
        )
    )
    return TestClient(app)


def send(ws, **data) -> None:
    ws.send_json({"v": 1, **data})


def test_the_real_app_serves_ws() -> None:
    with TestClient(create_app(web_dir=None)).websocket_connect("/ws") as ws:
        send(ws, type="session.hello", id="h", client="test", version="0")
        reply = ws.receive_json()
        assert reply["type"] == "session.welcome"
        assert reply["re"] == "h"
        assert len(reply["session_id"]) == 32


def test_load_robot_then_state(client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        send(ws, type="session.load_robot", id="l", name="two_link_arm")
        loaded = ws.receive_json()
        assert loaded == {
            "v": 1,
            "type": "session.robot_loaded",
            "re": "l",
            "name": "two_link_arm",
            "joint_order": ["shoulder", "elbow"],
            "home": pytest.approx([0.0, math.radians(45)]),
            "end_effectors": ["tip"],
        }
        state = ws.receive_json()
        assert state["type"] == "state"
        assert state["collision"] == {"ok": True, "pairs": []}  # Phase 2, P2-T6
        assert "re" not in state


def test_a_move_streams_state_until_it_stops(client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        send(ws, type="session.load_robot", name="two_link_arm")
        ws.receive_json(), ws.receive_json()
        target = [math.radians(10), math.radians(45)]  # ~83 ms at 120 deg/s
        send(ws, type="joints.command", q=target)
        states = []
        while True:
            st = ws.receive_json()
            assert st["type"] == "state"
            states.append(st)
            if not any(st["qd"]):
                break
        assert len(states) >= 3  # the first, some in between, the resting one
        assert states[-1]["q"] == pytest.approx(target)
        shoulder = [st["q"][0] for st in states]
        assert shoulder == sorted(shoulder)
        times = [st["t"] for st in states]
        assert times == sorted(times)


@pytest.mark.parametrize(
    ("raw", "code", "re"),
    [
        ("{not json", "BAD_MESSAGE", None),
        ("[1, 2]", "BAD_MESSAGE", None),
        (json.dumps({"v": 2, "type": "session.hello", "id": "a"}), "UNSUPPORTED_VERSION", "a"),
        (json.dumps({"type": "session.hello", "id": "b"}), "UNSUPPORTED_VERSION", "b"),
        (json.dumps({"v": 1, "type": "robot.fly", "id": "c"}), "BAD_MESSAGE", "c"),
        (json.dumps({"v": 1, "type": "joints.command", "id": "d"}), "BAD_MESSAGE", "d"),
        (json.dumps({"v": 1, "type": "joints.home", "id": "e"}), "NO_ROBOT", "e"),
    ],
)
def test_bad_messages_get_an_error_and_the_connection_survives(
    client: TestClient, raw: str, code: str, re: str | None
) -> None:
    with client.websocket_connect("/ws") as ws:
        ws.send_text(raw)
        err = ws.receive_json()
        assert err["type"] == "error"
        assert err["code"] == code
        assert err.get("re") == re
        send(ws, type="session.hello", client="t", version="0")
        assert ws.receive_json()["type"] == "session.welcome"


def test_validation_errors_name_the_field(client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        send(ws, type="joints.command", id="q", q=["a"], extra=1)
        err = ws.receive_json()
        assert err["code"] == "BAD_MESSAGE"
        assert any(d.startswith("q.0:") for d in err["details"])
        assert any(d.startswith("extra:") for d in err["details"])


def test_nan_is_rejected(client: TestClient) -> None:
    with client.websocket_connect("/ws") as ws:
        ws.send_text('{"v": 1, "type": "fk.compute", "id": "n", "q": [NaN, 0]}')
        assert ws.receive_json()["code"] == "BAD_MESSAGE"


def test_two_connections_with_different_robots_are_independent(client: TestClient) -> None:
    with client.websocket_connect("/ws") as a, client.websocket_connect("/ws") as b:
        send(a, type="session.load_robot", name="two_link_arm")
        send(b, type="session.load_robot", name="scara")
        assert a.receive_json()["name"] == "two_link_arm"
        a.receive_json()
        assert b.receive_json()["name"] == "scara"
        b.receive_json()

        send(a, type="fk.compute", id="fa", q=[0.1, 0.2])
        send(b, type="fk.compute", id="fb", q=[0.0, 0.0, 0.1, 0.0])
        ra, rb = a.receive_json(), b.receive_json()
        assert (ra["re"], rb["re"]) == ("fa", "fb")
        assert set(ra["links"]) == {"base", "upper_link", "fore_link"}
        assert "quill" in rb["links"]

        # A command on one tab leaves the other where it was.
        send(a, type="joints.home", id="ha")
        send(b, type="joints.command", q=[0.0, 0.0, 0.1, 0.0])
        send(a, type="session.hello", id="ping", client="t", version="0")
        while (m := a.receive_json())["type"] != "session.welcome":
            assert m["type"] == "state"
            assert len(m["q"]) == 2


def test_real_fk_end_to_end() -> None:
    """Through create_app, with the generic FK (no fakes)."""
    with TestClient(create_app(web_dir=None)).websocket_connect("/ws") as ws:
        send(ws, type="session.load_robot", name="two_link_arm")
        ws.receive_json()
        home = ws.receive_json()
        # Home (0, 45 deg): upper link 0.30 m along +X, fore link 0.25 m at 45 deg.
        c = 0.25 * math.cos(math.radians(45))
        assert home["ee"]["tip"] == pytest.approx([0.30 + c, c, 0.15])

        send(ws, type="fk.compute", id="f", q=[0.0, 0.0])
        res = ws.receive_json()
        tip = res["ee"]["tip"]
        assert [tip[3], tip[7], tip[11]] == pytest.approx([0.55, 0.0, 0.15])
        assert res["links"]["base"] == pytest.approx(
            [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]
        )


@pytest.mark.parametrize(
    ("robot", "solver"),
    [("articulated", "dls"), ("scara", "scara_analytic"), ("two_link_arm", "dls")],
)
def test_real_ik_end_to_end(robot: str, solver: str) -> None:
    """ik.solve with the real solvers: the reply, then a move that ends on the target."""
    catalog = RobotCatalog(ROBOTS)
    target = list(catalog.load(robot).display.default_target)
    with TestClient(create_app(web_dir=None)).websocket_connect("/ws") as ws:
        send(ws, type="session.load_robot", name=robot)
        ws.receive_json(), ws.receive_json()
        send(ws, type="ik.solve", id="ik", target={"xyz": target})
        res = ws.receive_json()
        assert res["type"] == "ik.result", res
        assert (res["re"], res["ok"], res["solver"], res["clamped"]) == ("ik", True, solver, False)
        assert res["error_m"] < 1e-4
        while not (st := ws.receive_json())["q"] == pytest.approx(res["q"]) or any(st["qd"]):
            assert st["type"] == "state"
        ee = next(iter(st["ee"].values()))
        assert ee == pytest.approx(target, abs=1e-4)

        # Without apply, the robot stays put; the answer is still there.
        send(ws, type="ik.solve", id="dry", target={"xyz": target}, apply=False)
        assert ws.receive_json()["re"] == "dry"
        send(ws, type="session.hello", id="ping", client="t", version="0")
        assert ws.receive_json()["type"] == "session.welcome"


def test_a_solver_that_does_not_fit_the_robot_is_ik_unavailable(tmp_path: Path) -> None:
    text = (ROBOTS / "two_link_arm.yaml").read_text(encoding="utf-8")
    (tmp_path / "two_link_arm.yaml").write_text(
        text.replace("solver: dls", "solver: scara_analytic")
    )
    with TestClient(create_app(web_dir=None, robots_dir=tmp_path)).websocket_connect("/ws") as ws:
        send(ws, type="session.load_robot", name="two_link_arm")
        loaded = ws.receive_json()
        assert loaded["type"] == "session.robot_loaded", loaded
        ws.receive_json()
        send(ws, type="ik.solve", id="ik", target={"xyz": [0.35, 0.2, 0.15]})
        err = ws.receive_json()
        assert (err["type"], err["code"], err["re"]) == ("error", "IK_UNAVAILABLE", "ik")
        assert "scara" in err["message"].lower()
