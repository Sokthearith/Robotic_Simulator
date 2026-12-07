"""The path interference check (Phase 4, P4-T3, docs/PLAN-phase-4.md Step 5).

``collision.first_collision`` samples the straight joint-space move between
two poses (at most 2° or 2 mm per joint between samples) and returns the
first sample where ``collision.check`` finds a contact. In hardware mode the
session runs it from the last accepted command to every target, after the
limit and target checks, and refuses a colliding way there with
``COLLISION`` and ``"at <fraction>"``; nothing reaches the device.

**The moves through the floor** (``THROUGH``) come from the v4 interference
sweep (``golden/v4_interference.json``): take a sweep pose where v4 finds a
contact, inside every joint limit, and turn one joint by -d and +d with d
growing in 2° steps from 10°, until both ends are clear of everything and
inside the limits. The straight move between the two ends then passes
through the sweep pose, which collides. The search (first hit per pose)
found these among others; the tests check every claim again.
"""

from __future__ import annotations

import json
import math
import random
import statistics
import time
from collections.abc import Iterator, Sequence
from pathlib import Path
from typing import Any

import numpy as np
import pytest
from fastapi.testclient import TestClient
from test_ws_hardware import ask, connect_fake, recv, send, until
from test_ws_motion import enable, fake, latest_state, nothing_sent, sent

from robotic_simulator.api.app import create_app
from robotic_simulator.collision import (
    PRISMATIC_STEP,
    REVOLUTE_STEP,
    CollisionPair,
    check,
    first_collision,
)
from robotic_simulator.collision.path import path_samples, path_steps, sample_hits
from robotic_simulator.hardware.devices.fake import FakeDevice
from robotic_simulator.hardware.manager import DeviceManager
from robotic_simulator.kinematics.fk import forward_kinematics
from robotic_simulator.model import RobotCatalog, RobotModel

ROOT = Path(__file__).resolve().parents[2]
CATALOG = RobotCatalog(ROOT / "robots")
BASELINE = json.loads((Path(__file__).parent / "golden/v4_interference.json").read_text("utf-8"))
ARM = CATALOG.load("articulated")
SWEEP = BASELINE["articulated"]["poses"]

THROUGH = [
    # (sweep pose, joint, d in degrees): what touches at the sweep pose
    (517, "elbow_pitch", 10),  # forearm housing and floor, at the middle
    (362, "wrist_pitch", 56),  # gripper finger and floor, from 30 % of the way
]


def pairs_at(model: RobotModel, q: Sequence[float]) -> tuple[CollisionPair, ...]:
    return check(model, forward_kinematics(model, q)).pairs


def inside_limits(model: RobotModel, q: Sequence[float]) -> bool:
    return all(
        j.limits.lower <= v <= j.limits.upper  # type: ignore[operator]
        for j, v in zip(model.moving_joints, q, strict=True)
    )


def through(index: int, joint: str, deg: float) -> tuple[list[float], list[float]]:
    """The two ends of a move through sweep pose ``index``: ``joint`` at -d and +d."""
    k = ARM.joint_order.index(joint)
    a, b = list(SWEEP[index]["q"]), list(SWEEP[index]["q"])
    a[k] -= math.radians(deg)
    b[k] += math.radians(deg)
    return a, b


def first_by_check(model: RobotModel, a: Sequence[float], b: Sequence[float]) -> int | None:
    """The index of the first sample where ``check`` itself finds a contact."""
    for k, q in enumerate(path_samples(model, a, b)):
        if pairs_at(model, q.tolist()):
            return k
    return None


# ---------------------------------------------------------------------------
# Sampling
# ---------------------------------------------------------------------------
def test_samples_are_at_most_2_degrees_apart_ends_included() -> None:
    home = list(ARM.home)
    turned = home.copy()
    turned[0] += math.radians(90)
    assert path_steps(ARM, home, turned) == 45  # exactly 90°: 45 steps of 2°
    turned[1] += math.radians(91)  # the joint that moves most sets the count
    assert path_steps(ARM, home, turned) == 46
    qs = path_samples(ARM, home, turned)
    assert qs.shape == (47, 6)
    assert qs[0].tolist() == home and qs[-1].tolist() == turned
    assert np.abs(np.diff(qs, axis=0)).max() <= REVOLUTE_STEP + 1e-12
    # No move: one sample, the pose itself.
    assert path_steps(ARM, home, home) == 0
    assert path_samples(ARM, home, home).tolist() == [home]
    with pytest.raises(ValueError, match="6 moving joints"):
        path_steps(ARM, home, home[:5])
    with pytest.raises(ValueError, match="finite"):
        path_steps(ARM, home, [math.nan, *home[1:]])


def test_a_prismatic_joint_is_sampled_every_2_mm() -> None:
    scara = CATALOG.load("scara")
    z = scara.joint_order.index("z_stroke")
    assert scara.joint("z_stroke").type == "prismatic"
    start = list(scara.home)  # z_stroke 0.15 m
    down = start.copy()
    down[z] = -0.3  # past the lower limit: a geometric test, not a move the session sends
    assert path_steps(scara, start, down) == 225  # 0.45 m / 2 mm
    qs = path_samples(scara, start, down)
    assert np.abs(np.diff(qs[:, z])).max() <= PRISMATIC_STEP + 1e-12
    # The stroke drives the tool flange through the spline nut housing; both ends are clear.
    assert pairs_at(scara, start) == () and pairs_at(scara, down) == ()
    hit = first_collision(scara, start, down)
    assert hit is not None
    first = first_by_check(scara, start, down)
    assert first is not None and hit.at == first / 225
    assert [(p.a, p.b) for p in hit.pairs] == [("spline nut housing", "tool flange")]
    # Inside the limits, the full stroke is clear.
    top = start.copy()
    top[z] = 0.3
    assert first_collision(scara, start, top) is None


# ---------------------------------------------------------------------------
# The same answer as check
# ---------------------------------------------------------------------------
@pytest.mark.parametrize("name", sorted(BASELINE))
def test_same_pairs_as_check_at_every_sweep_pose(name: str) -> None:
    model = CATALOG.load(name)
    poses = [pose["q"] for pose in BASELINE[name]["poses"]]
    got = sample_hits(model, poses)
    assert [i for i, q in enumerate(poses) if pairs_at(model, q) != got[i]] == []


def test_a_clear_path_is_clear_at_every_sample() -> None:
    home, zero = list(ARM.home), [0.0] * 6
    assert first_collision(ARM, home, zero) is None
    assert first_by_check(ARM, home, zero) is None
    assert first_collision(ARM, home, home) is None


# ---------------------------------------------------------------------------
# Paths through a contact
# ---------------------------------------------------------------------------
@pytest.mark.parametrize(("index", "joint", "deg"), THROUGH)
def test_a_path_through_the_floor_is_found_though_both_ends_are_clear(
    index: int, joint: str, deg: float
) -> None:
    a, b = through(index, joint, deg)
    assert SWEEP[index]["hits"] and inside_limits(ARM, SWEEP[index]["q"])
    assert inside_limits(ARM, a) and inside_limits(ARM, b)
    assert pairs_at(ARM, a) == () and pairs_at(ARM, b) == ()  # the target check passes
    hit = first_collision(ARM, a, b)
    assert hit is not None
    n = path_steps(ARM, a, b)
    first = first_by_check(ARM, a, b)
    assert first is not None and 0 < first < n
    # ``at`` names the first colliding sample: within one step of it (here exactly).
    assert abs(hit.at - first / n) <= 1 / n
    assert hit.at == first / n
    assert hit.pairs == pairs_at(ARM, path_samples(ARM, a, b)[first].tolist())
    assert all(p.b == "floor" for p in hit.pairs)
    # The way back collides too.
    back = first_collision(ARM, b, a)
    assert back is not None and 0 < back.at < 1


def test_a_contact_at_the_start_can_be_left_but_a_new_one_still_counts() -> None:
    p = SWEEP[517]["q"]  # forearm housing on the floor
    start_pairs = pairs_at(ARM, p)
    assert [(x.a, x.b) for x in start_pairs] == [("forearm housing", "floor")]
    a, _ = through(517, "elbow_pitch", 10)
    out = first_collision(ARM, p, a)
    assert out is not None and out.at == 0.0 and out.pairs == start_pairs
    assert first_collision(ARM, p, a, ignore_start=True) is None
    # Shoulder up 20° from there (past its limit, for the geometry): the upper
    # arm reaches the floor at 60 %; the start contact is left out of the pairs.
    k = ARM.joint_order.index("shoulder_pitch")
    lifted = list(p)
    lifted[k] += math.radians(20)
    hit = first_collision(ARM, p, lifted, ignore_start=True)
    assert hit is not None and hit.at == pytest.approx(0.6)
    assert hit.pairs and not set(hit.pairs) & set(start_pairs)
    at_sample = pairs_at(ARM, path_samples(ARM, p, lifted)[6].tolist())
    assert hit.pairs == tuple(x for x in at_sample if x not in start_pairs)


# ---------------------------------------------------------------------------
# Speed
# ---------------------------------------------------------------------------
def _clear_90_degree_moves(count: int) -> list[tuple[list[float], list[float]]]:
    """Moves of the 6-joint arm where every joint turns and the largest turn is 90°.

    Clear all the way (inside the limits, no contact at any sample), so the
    check can't stop early: the slowest case for its size.
    """
    rng = random.Random(4)
    lows = np.array([j.limits.lower for j in ARM.moving_joints])
    highs = np.array([j.limits.upper for j in ARM.moving_joints])
    moves: list[tuple[list[float], list[float]]] = []
    while len(moves) < count:
        a = np.array([rng.uniform(lo, hi) for lo, hi in zip(lows, highs, strict=True)])
        d = np.array([rng.uniform(-1, 1) for _ in range(6)])
        b = a + d * math.radians(90) / np.abs(d).max()
        if np.all((b >= lows) & (b <= highs)) and first_collision(ARM, a, b) is None:
            moves.append((a.tolist(), b.tolist()))
    return moves


def test_a_90_degree_move_of_the_6_joint_arm_is_checked_in_under_20_ms() -> None:
    moves = _clear_90_degree_moves(20)
    assert all(path_steps(ARM, a, b) == 45 for a, b in moves)
    times = []
    for a, b in moves:
        t0 = time.perf_counter()
        assert first_collision(ARM, a, b) is None
        times.append(time.perf_counter() - t0)
    assert statistics.median(times) < 0.020


# ---------------------------------------------------------------------------
# Over the WebSocket, against FakeDevice
# ---------------------------------------------------------------------------
@pytest.fixture
def app() -> Any:
    return create_app(web_dir=None, hardware=DeviceManager(status_period=None))


@pytest.fixture
def client(app: Any) -> Iterator[TestClient]:
    with TestClient(app) as c:
        yield c


def arm_on_fake(ws: Any, app: Any, *, mode: str = "hardware") -> tuple[str, FakeDevice]:
    """The articulated arm on a 6-channel FakeDevice, every joint mapped 1:1 (not enabled)."""
    ask(ws, type="session.load_robot", name="articulated")
    dev = connect_fake(ws, channels=6)["device"]
    for ch, joint in enumerate(ARM.joint_order):
        ask(ws, type="hw.map", joint=joint, device=dev, channel=ch)
    if mode == "hardware":
        assert ask(ws, type="session.set_mode", mode="hardware")["mode"] == "hardware"
    return dev, fake(app, dev)


def move(ws: Any, device: FakeDevice, q: Sequence[float]) -> None:
    """``joints.command`` that goes out: one ``SET_POSITION`` per channel."""
    start = len(device.received)
    send(ws, type="joints.command", q=list(q))
    until(lambda: len(sent(device, "SET_POSITION", start)) == 6)


def test_a_move_whose_path_collides_is_refused_and_sends_nothing(
    app: Any, client: TestClient
) -> None:
    a, b = through(362, "wrist_pitch", 56)
    expected = first_collision(ARM, a, b)
    assert expected is not None
    assert first_collision(ARM, [0.0] * 6, a) is None  # the way from the enable pose
    with client.websocket_connect("/ws") as ws:
        _, device = arm_on_fake(ws, app)
        enable(ws)
        assert latest_state(ws)["q_cmd"] == pytest.approx([0.0] * 6, abs=1e-9)
        move(ws, device, a)
        start = len(device.received)
        refused = ask(ws, type="joints.command", q=b)
        assert refused["code"] == "COLLISION"
        assert "of the way to the target" in refused["message"]
        *pairs, at = refused["details"]
        assert pairs == [f"{p.a} and {p.b}" for p in expected.pairs]
        assert at == f"at {expected.at:.4g}"
        assert 0 < float(at.removeprefix("at ")) < 1
        nothing_sent(device, start)
        assert sent(device, "SET_POSITION", start) == []
        assert latest_state(ws)["q_cmd"] == pytest.approx(a, abs=1e-9)
        # A clear move still goes out: back the way it came.
        move(ws, device, [0.0] * 6)


def test_ik_with_apply_checks_the_path_too(app: Any, client: TestClient) -> None:
    a, b = through(521, "wrist_pitch", 14)  # gripper body on the floor at the sweep pose
    ee = ARM.end_effectors[0].name
    target = {"xyz": forward_kinematics(ARM, b).end_effectors[ee][:3, 3].tolist()}
    with client.websocket_connect("/ws") as ws:
        _, device = arm_on_fake(ws, app)
        enable(ws)
        move(ws, device, a)
        solved = ask(ws, type="ik.solve", target=target, apply=False)
        assert solved["ok"] and pairs_at(ARM, solved["q"]) == ()  # a clear target ...
        expected = first_collision(ARM, a, solved["q"])
        assert expected is not None  # ... on the far side of the floor
        start = len(device.received)
        refused = ask(ws, type="ik.solve", target=target, apply=True)
        assert refused["code"] == "COLLISION"
        assert refused["details"][-1] == f"at {expected.at:.4g}"
        nothing_sent(device, start)


def test_a_move_out_of_a_contact_is_allowed(app: Any, client: TestClient) -> None:
    p = SWEEP[517]["q"]  # forearm housing on the floor, inside every limit
    a, _ = through(517, "elbow_pitch", 10)
    with client.websocket_connect("/ws") as ws:
        _, device = arm_on_fake(ws, app)
        for joint, value in zip(ARM.joint_order, p, strict=True):
            assert ask(ws, type="hw.set_zero", joint=joint, value=value)["type"] == "hw.zeroed"
        enable(ws)  # the motors hold the arm where it rests
        here = latest_state(ws)["q_cmd"]
        assert here == pytest.approx(p, abs=1e-6)  # the protocol rounds positions
        assert pairs_at(ARM, here)  # in contact ...
        assert first_collision(ARM, here, a) is not None  # ... from the first sample on
        move(ws, device, a)


def test_simulation_mode_does_not_check_the_path(app: Any, client: TestClient) -> None:
    a, b = through(362, "wrist_pitch", 56)
    with client.websocket_connect("/ws") as ws:
        _, device = arm_on_fake(ws, app, mode="simulation")
        start = len(device.received)
        send(ws, id="to-a", type="joints.command", q=a)
        send(ws, id="to-b", type="joints.command", q=b)
        deadline = time.monotonic() + 0.3
        while (left := deadline - time.monotonic()) > 0:
            try:
                msg = recv(ws, left)
            except TimeoutError:
                break
            assert msg["type"] != "error", msg
        state = latest_state(ws)
        assert state["source"] == "simulated"
        assert state["q_cmd"] == pytest.approx(b, abs=1e-9)
        nothing_sent(device, start)
