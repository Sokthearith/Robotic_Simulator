"""The path interference check (Phase 4, P4-T3 and P4-H3, docs/PLAN-phase-4.md Step 5).

``collision.first_collision`` samples the straight joint-space move between
two poses (at most 2° or 2 mm per joint between samples) and returns the
first sample where ``collision.check`` finds a contact. The arm doesn't move
along that line: each joint ramps at its own acceleration, so the path bends
off it (``test_sync_moves.py``). ``collision.trajectory_samples`` samples the
predicted motion in time instead (the same 2° / 2 mm bound), and
``first_collision_along`` runs the same check on those samples. In hardware
mode the session runs that from the last accepted command to every target,
with the synchronized speeds it is about to send, after the limit and target
checks, and refuses a colliding way there with ``COLLISION`` and ``details``
``{pairs, at}`` (``at``: the fraction of the move *time*); nothing reaches the
device.

**The moves through the floor** (``THROUGH``) come from the v4 interference
sweep (``golden/v4_interference.json``): take a sweep pose where v4 finds a
contact, inside every joint limit, and turn one joint by -d and +d with d
growing in 2° steps from 10°, until both ends are clear of everything and
inside the limits. The straight move between the two ends then passes
through the sweep pose, which collides. The search (first hit per pose)
found these among others; the tests check every claim again. They turn one
joint only, so the predicted motion follows the line there too.

**Clear line, colliding motion** (``BENT``, the case P4-H3 exists for). The
elbow (360°/s²) turns by 88° while the wrist (720°/s²) pitches by 69°: the
synchronized wrist ramps faster, so it leads in the first half of the move
and lags in the second, and the gripper swings off the line by 5° (joint
space) at full speed. Found by a seeded random search (a throwaway script,
not kept): random whole-degree starts in the pitch plane with such a
move, each shifted along the shoulder (both ends by the same amount, so the
line and the motion shift together) in 1° steps toward the floor until the
line or an end would collide; at the last clear shift, the 100 % motion
already puts a gripper finger into the floor. The line is clear by less than
1° of shoulder there. At the 25 % first-motion speed the bend is small and
the motion stays clear. FakeDevice's own motion (``SimChannel``) agrees:
into the floor at 100 %, clear at 25 %. The tests check every claim again.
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
from test_sync_moves import run
from test_ws_hardware import ask, connect_fake, homed, recv, send, until
from test_ws_motion import enable, fake, latest_state, nothing_sent, sent

from robotic_simulator.api.app import create_app
from robotic_simulator.collision import (
    PRISMATIC_STEP,
    REVOLUTE_STEP,
    CollisionPair,
    Trajectory,
    check,
    first_collision,
    first_collision_along,
    trajectory_samples,
)
from robotic_simulator.collision.checker import _plan
from robotic_simulator.collision.path import _inner_box, path_samples, path_steps, sample_hits
from robotic_simulator.collision.shapes import COLL_TOL, Box, Cyl, Hole, Hull, Sphere, bounding_box
from robotic_simulator.collision.shapes import inside as shape_inside
from robotic_simulator.hardware.devices.fake import FakeDevice
from robotic_simulator.hardware.manager import DeviceManager
from robotic_simulator.kinematics.fk import forward_kinematics
from robotic_simulator.model import RobotCatalog, RobotModel
from robotic_simulator.session.robot_session import synchronized_speeds, velocity_limit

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


BENT = ([0, -55, -47, 0, 30, 0], [0, -55, -135, 0, -39, 0])
"""Degrees: a clear line whose predicted motion at full speed touches the floor."""


def bent() -> tuple[list[float], list[float]]:
    return [math.radians(x) for x in BENT[0]], [math.radians(x) for x in BENT[1]]


def predicted(
    model: RobotModel, a: Sequence[float], b: Sequence[float], speed: float
) -> Trajectory:
    """The motion the session predicts for ``a`` -> ``b`` at ``speed`` (synchronized)."""
    joints = model.moving_joints
    caps = [speed * velocity_limit(j) for j in joints]
    accelerations = [j.limits.acceleration for j in joints]
    delta = [y - x for x, y in zip(a, b, strict=True)]
    return trajectory_samples(
        model, a, b, synchronized_speeds(delta, caps, accelerations), accelerations
    )


def predicted_hit(model: RobotModel, a: Sequence[float], b: Sequence[float], speed: float) -> Any:
    """What the session finds on the way ``a`` -> ``b`` at ``speed``, contacts at ``a`` ignored."""
    way = predicted(model, a, b, speed)
    return first_collision_along(model, way.q, way.at, ignore_start=True)


def details(hit: Any) -> dict[str, Any]:
    """The ``details`` of a path ``COLLISION`` (WEBSOCKET_API.md §6): ``{pairs, at}``."""
    return {"pairs": [[p.a, p.b] for p in hit.pairs], "at": round(hit.at, 4)}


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


INNER_SHAPES = [
    Box(0.05, 0.02, 0.1),
    Cyl(0.03, 0.05, 0.04, 0.0),
    Cyl(0.04, 0.04, 0.02, 0.03),  # a tube
    Sphere(0.03),
    Hull(0.04, 0.02, 0.1, 0.01),
    Hull(0.02, 0.04, 0.1, 0.01, (Hole(0.0, 0.05, 0.01),)),
    Hull(0.0605, 0.001, 0.06, 0.01),  # one circle almost holds the other: sa near 1
    Hull(0.001, 0.0605, 0.06, 0.01),  # sa near -1
]


@pytest.mark.parametrize("name", sorted(p.stem for p in (ROOT / "robots").glob("*.yaml")))
def test_the_inner_box_holds_every_point_inside_a_part(name: str) -> None:
    """The narrow phase culls with ``_inner_box``: nothing ``inside`` counts may fall outside it."""
    model_shapes = [p.shape for p in _plan(CATALOG.load(name)).parts]
    rng = np.random.default_rng(7)
    for shape in [*model_shapes, *INNER_SHAPES]:
        lo, hi = bounding_box(shape)
        inner_lo, inner_hi = _inner_box(shape)
        # Points over the whole box, and crowded near its faces, where the shrink is.
        pts = rng.uniform(lo, hi, (20_000, 3))
        face = rng.integers(0, 3, 20_000)
        pts[np.arange(20_000), face] = np.where(
            rng.random(20_000) < 0.5, lo[face], hi[face]
        ) + rng.uniform(-2 * COLL_TOL, 2 * COLL_TOL, 20_000)
        ok = shape_inside(shape, pts)
        assert ok.any() or isinstance(shape, Hull), shape
        out = ok & np.any((pts < inner_lo) | (pts > inner_hi), axis=1)
        assert not out.any(), (shape, pts[out][:3])
        shrunk = (hi - lo) - (inner_hi - inner_lo) > 2 * COLL_TOL - 1e-8
        thin = (
            isinstance(shape, Hull)
            and min(shape.r1 * (1 + shape.sa), shape.r2 * (1 - shape.sa)) < COLL_TOL
        )
        assert shrunk.tolist() == [True, not thin, True], shape  # y kept only for a thin hull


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
# The predicted motion (P4-H3)
# ---------------------------------------------------------------------------
def test_along_the_line_samples_it_is_the_line_check() -> None:
    for index, joint, deg in THROUGH:
        a, b = through(index, joint, deg)
        assert first_collision_along(ARM, path_samples(ARM, a, b)) == first_collision(ARM, a, b)
    with pytest.raises(ValueError, match="6 moving joints"):
        first_collision_along(ARM, [[0.0] * 5])
    with pytest.raises(ValueError, match="values of at"):
        first_collision_along(ARM, [[0.0] * 6, [0.1] * 6], [0.0])


def test_a_one_joint_move_follows_the_line_at_any_speed() -> None:
    """One joint: the motion stays on the line, only the timing differs."""
    for index, joint, deg in THROUGH:
        a, b = through(index, joint, deg)
        line = first_collision(ARM, a, b)
        assert line is not None
        for speed in (0.25, 1.0):
            way = predicted(ARM, a, b, speed)
            k = ARM.joint_order.index(joint)
            others = [i for i in range(6) if i != k]
            assert np.all(way.q[:, others] == np.asarray(a)[others])
            hit = first_collision_along(ARM, way.q, way.at)
            assert hit is not None and hit.pairs == line.pairs
            # ``at`` is time now: the ramp makes the first part of the way slow.
            assert hit.at >= line.at - 1e-9


def test_a_clear_line_can_hide_a_collision_on_the_predicted_motion() -> None:
    a, b = bent()
    assert inside_limits(ARM, a) and inside_limits(ARM, b)
    assert pairs_at(ARM, a) == () and pairs_at(ARM, b) == ()  # the target check passes
    assert first_collision(ARM, a, b) is None  # the line is clear
    # Shift it by one degree of shoulder towards the floor and the line touches.
    k = ARM.joint_order.index("shoulder_pitch")
    lower_a, lower_b = list(a), list(b)
    lower_a[k] -= math.radians(1)
    lower_b[k] -= math.radians(1)
    assert first_collision(ARM, lower_a, lower_b) is not None
    # At full speed the predicted motion bends 5° off the line, into the floor.
    hit = predicted_hit(ARM, a, b, 1.0)
    assert hit is not None and 0.6 < hit.at < 0.8
    assert {(p.a, p.b) for p in hit.pairs} == {("gripper finger", "floor")}
    # At the 25 % first-motion speed it bends less and stays clear.
    assert predicted_hit(ARM, a, b, 0.25) is None
    # FakeDevice's motion (the motor, lag included) agrees at both speeds.
    accelerations = [j.limits.acceleration for j in ARM.moving_joints]
    delta = [y - x for x, y in zip(a, b, strict=True)]
    for speed, collides in ((1.0, True), (0.25, False)):
        caps = [speed * velocity_limit(j) for j in ARM.moving_joints]
        _, pos, _ = run(delta, synchronized_speeds(delta, caps, accelerations), accelerations)
        touches = [
            k for k, pairs in enumerate(sample_hits(ARM, (np.asarray(a) + pos[::5]))) if pairs
        ]
        assert bool(touches) == collides, speed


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


@pytest.mark.parametrize("speed", [0.25, 1.0])
def test_the_predicted_motion_of_a_90_degree_move_is_checked_in_under_20_ms(
    speed: float,
) -> None:
    """What the session runs: synchronized speeds, sampling and the check (about 10 ms)."""
    moves = [
        (a, b) for a, b in _clear_90_degree_moves(20) if predicted_hit(ARM, a, b, speed) is None
    ]
    assert len(moves) >= 15
    times = []
    for a, b in moves:
        t0 = time.perf_counter()
        assert predicted_hit(ARM, a, b, speed) is None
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
    return dev, homed(fake(app, dev))


def move(ws: Any, device: FakeDevice, q: Sequence[float]) -> None:
    """``joints.command`` that goes out: one ``SET_POSITION`` per channel."""
    start = len(device.received)
    send(ws, type="joints.command", q=list(q))
    until(lambda: len(sent(device, "SET_POSITION", start)) == 6)


def test_a_move_whose_path_collides_is_refused_and_sends_nothing(
    app: Any, client: TestClient
) -> None:
    a, b = through(362, "wrist_pitch", 56)
    # What the session checks: the motion at the 25 % first-motion speed.
    expected = predicted_hit(ARM, a, b, 0.25)
    assert expected is not None
    assert predicted_hit(ARM, [0.0] * 6, a, 0.25) is None  # the way from the enable pose
    with client.websocket_connect("/ws") as ws:
        _, device = arm_on_fake(ws, app)
        enable(ws)
        assert latest_state(ws)["q_cmd"] == pytest.approx([0.0] * 6, abs=1e-9)
        move(ws, device, a)
        start = len(device.received)
        refused = ask(ws, type="joints.command", q=b)
        assert refused["code"] == "COLLISION"
        assert "of the way to the target" in refused["message"]
        assert refused["details"] == details(expected)
        assert 0 < refused["details"]["at"] < 1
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
        assert first_collision(ARM, a, solved["q"]) is not None  # ... beyond the floor
        expected = predicted_hit(ARM, a, solved["q"], 0.25)
        assert expected is not None
        start = len(device.received)
        refused = ask(ws, type="ik.solve", target=target, apply=True)
        assert refused["code"] == "COLLISION"
        assert refused["details"] == details(expected)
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
        assert predicted_hit(ARM, here, a, 0.25) is None  # ignored: it is a start contact
        move(ws, device, a)


def test_the_same_move_is_refused_at_full_speed_and_sent_at_25_percent(
    app: Any, client: TestClient
) -> None:
    """The case P4-H3 exists for, end to end: the line is clear, the motion isn't."""
    a, b = bent()
    expected = predicted_hit(ARM, a, b, 1.0)
    assert expected is not None and first_collision(ARM, a, b) is None
    assert predicted_hit(ARM, [0.0] * 6, a, 0.25) is None  # the way from the enable pose
    with client.websocket_connect("/ws") as ws:
        _, device = arm_on_fake(ws, app)
        enable(ws)
        move(ws, device, a)
        assert ask(ws, type="hw.speed", fraction=1.0)["speed"] == 1.0
        start = len(device.received)
        refused = ask(ws, type="joints.command", q=b)
        assert refused["code"] == "COLLISION", refused
        assert refused["details"] == details(expected)
        nothing_sent(device, start)
        assert latest_state(ws)["q_cmd"] == pytest.approx(a, abs=1e-9)
        # Slower, the arm bends less and clears the floor: the move goes out.
        assert ask(ws, type="hw.speed", fraction=0.25)["speed"] == 0.25
        move(ws, device, b)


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
