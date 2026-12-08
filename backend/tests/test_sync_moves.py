"""Synchronized hardware moves (Phase 4, P4-H1 and P4-H3): every joint arrives together.

The path check (``collision/path.py``, SAFETY.md rule 7) first checked the
straight joint-space line from ``q_cmd`` to the target. With one speed cap per joint
(``speed`` × velocity limit), a joint with a short move finished early and the
arm left that line by up to ~50°. Now ``synchronized_speeds`` lowers every
joint's ``vel_max`` but the slowest one's so that all of them take the same
time with the device's trapezoid. What's left is the bend while the joints
speed up and slow down at their own configured accelerations, which a
``SET_POSITION`` can't change. Measured in FakeDevice's motion model
(``SimChannel``, 1 ms steps, the motor's lag included), as the largest
joint-space distance from the line, over about 1,350 random moves within the
limits per robot and speed:

============== ======= ======= ========
robot           25 %    50 %    100 %
============== ======= ======= ========
two_link_arm    0.38°   1.47°   5.2°
articulated     1.51°   5.1°    15.7°
============== ======= ======= ========

Before (one cap per joint), on a few typical moves: up to 30° (two_link_arm)
and 49° (articulated) at 25 %. The bend grows about with the square of the
speed: under the path check's 2° step at the 25 % first-motion cap (rule 9),
above it from 50 % on the articulated arm and at full speed on both.

**So the check follows the predicted motion** (P4-H3): every joint on its own
trapezoid (``collision.trajectory_samples``) with the synchronized speeds,
sampled in time. FakeDevice's trajectory (``SimChannel.sp``) matches that
model to a fraction of a degree, and the motor's first-order lag
(``LAG_S`` = 20 ms) trails it by up to ~4° (two_link_arm) and ~6°
(articulated) at full speed, but it trails *along* the predicted path: the
motor is never more than about 0.1° off it. All joints lag the same way, so
the lag is a delay, not a change of path. That is 5 % of the 2° sampling
step, so the check leaves the lag out rather than add a margin. Largest
values over 20 random moves within the limits per robot and speed (P4-H3's
``lag.py``; the tests below check the moves of ``MOVES`` at full speed):

============== ===== ============== ============== =================
robot          speed  trajectory vs   motor off the   motor behind the
                      model (time)    predicted path  trajectory (time)
============== ===== ============== ============== =================
two_link_arm    25 %   0.03°          0.04°           1.0°
two_link_arm   100 %   0.11°          0.05°           4.2°
articulated     25 %   0.04°          0.07°           1.6°
articulated    100 %   0.15°          0.10°           5.7°
============== ===== ============== ============== =================
"""

from __future__ import annotations

import math
import random
from collections.abc import Iterator, Sequence
from typing import Any

import numpy as np
import pytest
from fastapi.testclient import TestClient
from test_ws_hardware import ask, send, until
from test_ws_motion import ELBOW, SHOULDER, enable, sent, to_joint, two_link

from robotic_simulator.api.app import create_app
from robotic_simulator.collision import PRISMATIC_STEP, REVOLUTE_STEP, trajectory_samples
from robotic_simulator.collision.path import path_steps
from robotic_simulator.hardware.devices.fake import PHYSICS_STEP_S, SimChannel
from robotic_simulator.hardware.manager import TELEMETRY_HZ, DeviceManager
from robotic_simulator.hardware.protocol import messages as m
from robotic_simulator.model import RobotCatalog
from robotic_simulator.session.robot_session import (
    move_time,
    synchronized_speeds,
    velocity_limit,
)

DEG = math.radians
CATALOG = RobotCatalog()


def deviation(
    points: Sequence[Sequence[float]], start: Sequence[float], end: Sequence[float]
) -> float:
    """The largest distance (joint space) of ``points`` from the segment ``start``-``end``."""
    d = [b - a for a, b in zip(start, end, strict=True)]
    n2 = sum(x * x for x in d)
    worst = 0.0
    for p in points:
        r = [x - a for x, a in zip(p, start, strict=True)]
        s = min(1.0, max(0.0, sum(x * y for x, y in zip(r, d, strict=True)) / n2))
        worst = max(worst, math.dist(r, [s * x for x in d]))
    return worst


def run(
    delta: Sequence[float], speeds: Sequence[float], accelerations: Sequence[float]
) -> tuple[np.ndarray, np.ndarray, float]:
    """FakeDevice's motion model from rest, every physics step until the motor arrives.

    Returns the trajectory (``sp``) and the motor (``pos``), (steps, J) each,
    the first row after one step, and the arrival spread of the trajectories, s.
    """
    channels = []
    for d, v, a in zip(delta, speeds, accelerations, strict=True):
        c = SimChannel(0, m.JointLimits(min=-100.0, max=100.0, vel=1e9, acc=a))
        c.enabled, c.mode, c.target, c.vel_cap = True, "position", d, v
        channels.append(c)
    sp: list[list[float]] = []
    pos: list[list[float]] = []
    arrived: list[int | None] = [None] * len(delta)
    for step in range(60_000):
        for i, c in enumerate(channels):
            c.step(PHYSICS_STEP_S, math.inf)
            if arrived[i] is None and c.sp == c.target:
                arrived[i] = step
        sp.append([c.sp for c in channels])
        pos.append([c.pos for c in channels])
        if all(abs(c.pos - d) < 1e-7 for c, d in zip(channels, delta, strict=True)):
            break
    steps = [a for a, d in zip(arrived, delta, strict=True) if d != 0.0]
    assert None not in steps, "a joint never arrived"
    spread = (max(steps) - min(steps)) * PHYSICS_STEP_S  # type: ignore[type-var,operator]
    return np.array(sp), np.array(pos), spread


def simulate(
    delta: Sequence[float], speeds: Sequence[float], accelerations: Sequence[float]
) -> tuple[float, float]:
    """FakeDevice's motion model from rest: (largest distance from the line, arrival spread s)."""
    _, pos, spread = run(delta, speeds, accelerations)
    return deviation(pos.tolist(), [0.0] * len(delta), delta), spread


def trapezoid(distance: float, speed: float, acceleration: float | None, t: float) -> float:
    """Distance travelled after ``t`` s by a rest-to-rest trapezoid (or triangle).

    Written out on its own, to check ``trajectory_samples`` against.
    """
    d = abs(distance)
    if d == 0.0:
        return 0.0
    if acceleration is None:
        return min(d, speed * t)
    peak = min(speed, math.sqrt(acceleration * d))  # a short move never reaches speed
    ramp = peak / acceleration
    end = d / peak + ramp
    if t <= 0.0:
        return 0.0
    if t >= end:
        return d
    if t < ramp:
        return acceleration * t * t / 2.0
    if t > end - ramp:
        return d - acceleration * (end - t) ** 2 / 2.0
    return peak * ramp / 2.0 + peak * (t - ramp)


def model_at(
    delta: Sequence[float],
    speeds: Sequence[float],
    accelerations: Sequence[float | None],
    times: Sequence[float],
) -> np.ndarray:
    """``trapezoid`` for every joint at every time, from 0: (times, J)."""
    return np.array(
        [
            [
                math.copysign(trapezoid(d, v, a, t), d)
                for d, v, a in zip(delta, speeds, accelerations, strict=True)
            ]
            for t in times
        ]
    )


def limits(robot: str) -> tuple[list[float], list[float]]:
    joints = CATALOG.load(robot).moving_joints
    accelerations = [j.limits.acceleration for j in joints]
    assert all(a is not None for a in accelerations)
    return [velocity_limit(j) for j in joints], accelerations  # type: ignore[return-value]


# ---------------------------------------------------------------------------
# synchronized_speeds
# ---------------------------------------------------------------------------
def test_without_acceleration_the_speeds_are_proportional_to_the_move() -> None:
    delta, caps = [0.4, -0.2, 0.1], [0.5, 0.8, 0.05]
    speeds = synchronized_speeds(delta, caps, [None, None, None])
    # The third joint is the slowest (0.1 / 0.05 = 2 s) and keeps its cap.
    assert speeds[2] == caps[2]
    assert speeds == pytest.approx([abs(d) / 2.0 for d in delta])
    assert all(v <= c for v, c in zip(speeds, caps, strict=True))


@pytest.mark.parametrize("seed", range(5))
def test_every_joint_takes_the_same_time_and_none_exceeds_its_cap(seed: int) -> None:
    rng = random.Random(seed)
    for _ in range(200):
        n = rng.randint(1, 6)
        delta = [
            rng.choice([0.0, rng.uniform(-6.0, 6.0), rng.uniform(-1e-4, 1e-4)]) for _ in range(n)
        ]
        caps = [rng.uniform(0.01, 5.0) for _ in range(n)]
        accelerations = [rng.choice([None, rng.uniform(0.1, 50.0)]) for _ in range(n)]
        speeds = synchronized_speeds(delta, caps, accelerations)
        assert all(0 < v <= c for v, c in zip(speeds, caps, strict=True))
        times = [
            move_time(d, v, a)
            for d, v, a in zip(delta, speeds, accelerations, strict=True)
            if d != 0.0
        ]
        if times:
            assert max(times) == pytest.approx(min(times), rel=1e-9)
            slowest = max(
                move_time(d, c, a)
                for d, c, a in zip(delta, caps, accelerations, strict=True)
                if d != 0.0
            )
            assert max(times) == pytest.approx(slowest, rel=1e-9)  # no slower than needed


def test_a_joint_that_does_not_move_keeps_its_cap() -> None:
    caps, acc = [0.5, 0.8], [6.0, 9.0]
    assert synchronized_speeds([0.3, 0.0], caps, acc)[1] == 0.8
    assert synchronized_speeds([0.0, 0.0], caps, acc) == caps  # nothing moves
    with pytest.raises(ValueError, match="expected 2"):
        synchronized_speeds([0.1, 0.2], [0.5], acc)


def test_the_slowest_joint_keeps_its_cap_and_a_short_move_its_peak_speed() -> None:
    # Trapezoid: the slowest joint cruises at its cap.
    assert synchronized_speeds([2.0, 0.1], [0.5, 0.5], [6.0, 6.0])[0] == 0.5
    # Triangle (the move is too short to reach the cap): the peak speed sqrt(a d).
    assert synchronized_speeds([0.01, 0.0], [0.5, 0.5], [6.0, 6.0])[0] == pytest.approx(
        math.sqrt(6.0 * 0.01)
    )


# ---------------------------------------------------------------------------
# The path in FakeDevice's motion model
# ---------------------------------------------------------------------------
MOVES = {
    "two_link_arm": [(90, 10), (90, -45), (30, 120), (120, 115), (5, 0.5), (265, 183)],
    "articulated": [
        (90, 30, -60, 0, 45, 90),
        (10, 40, -80, 0, 0, 0),
        (120, -30, 60, 150, -90, 180),
        (5, 2, -3, 5, 5, 5),
        (-153, -146, 37, 128, 149, 100),
    ],
}
BOUND_25 = {"two_link_arm": DEG(0.4), "articulated": DEG(1.6)}
"""The largest bend at the 25 % first-motion cap over the random sweep (module docstring)."""
MODEL_BOUND = {"two_link_arm": 0.15, "articulated": 0.2}
"""Degrees: FakeDevice's trajectory against the trapezoid model, at any time (full speed)."""
LAG_BOUND = 0.15
"""Degrees: the motor off the predicted path (full speed; ~0.1° over the random sweep)."""


@pytest.mark.parametrize("robot", sorted(MOVES))
def test_at_the_first_motion_speed_the_arm_stays_within_the_sampling_step(robot: str) -> None:
    velocities, accelerations = limits(robot)
    caps = [0.25 * v for v in velocities]
    for move in MOVES[robot]:
        delta = [DEG(x) for x in move]
        bend, spread = simulate(
            delta, synchronized_speeds(delta, caps, accelerations), accelerations
        )
        assert bend <= BOUND_25[robot] < DEG(2.0), move
        assert spread <= 1.0 / TELEMETRY_HZ, move
        if robot == "articulated" and move == MOVES[robot][0]:
            # One cap per joint, as before: far off the line, arrivals a second apart.
            before, late = simulate(delta, caps, accelerations)
            assert before > DEG(20.0) and late > 1.0


def test_at_full_speed_the_bend_can_exceed_the_sampling_step() -> None:
    """Why the check follows the predicted motion: at 100 % the bend is more than 2°."""
    velocities, accelerations = limits("articulated")
    delta = [DEG(x) for x in MOVES["articulated"][0]]
    bend, spread = simulate(
        delta, synchronized_speeds(delta, velocities, accelerations), accelerations
    )
    assert DEG(2.0) < bend < DEG(16.0)
    assert spread <= 1.0 / TELEMETRY_HZ


# ---------------------------------------------------------------------------
# The predicted motion (P4-H3): what the path check samples
# ---------------------------------------------------------------------------
def random_moves(robot: str, count: int, seed: int) -> list[tuple[list[float], list[float]]]:
    """Moves between random poses inside the limits; some joints stay put."""
    rng = random.Random(seed)
    joints = CATALOG.load(robot).moving_joints
    moves = []
    for _ in range(count):
        a = [rng.uniform(j.limits.lower, j.limits.upper) for j in joints]  # type: ignore[arg-type]
        b = [
            x if rng.random() < 0.2 else rng.uniform(j.limits.lower, j.limits.upper)  # type: ignore[arg-type]
            for j, x in zip(joints, a, strict=True)
        ]
        moves.append((a, b))
    return moves


@pytest.mark.parametrize("robot", ["two_link_arm", "articulated", "scara"])
@pytest.mark.parametrize("speed", [0.25, 1.0])
def test_the_predicted_samples_follow_the_synchronized_trapezoids(robot: str, speed: float) -> None:
    model = CATALOG.load(robot)
    joints = model.moving_joints
    velocities = [velocity_limit(j) for j in joints]
    accelerations = [j.limits.acceleration for j in joints]
    caps = [speed * v for v in velocities]
    steps = np.array([PRISMATIC_STEP if j.type == "prismatic" else REVOLUTE_STEP for j in joints])
    for a, b in random_moves(robot, 25, seed=len(robot)):
        delta = [y - x for x, y in zip(a, b, strict=True)]
        speeds = synchronized_speeds(delta, caps, accelerations)
        way = trajectory_samples(model, a, b, speeds, accelerations)
        # The move time is the slowest joint's at its cap, as synchronized_speeds plans it.
        slowest = max(
            move_time(d, c, acc)
            for d, c, acc in zip(delta, caps, accelerations, strict=True)
            if d != 0.0
        )
        assert way.duration == pytest.approx(slowest, rel=1e-12)
        # Time from 0 to 1, forward; the ends exactly.
        assert way.at[0] == 0.0 and way.at[-1] == 1.0 and np.all(np.diff(way.at) > 0)
        assert way.q[0].tolist() == a and way.q[-1].tolist() == b
        # Every sample is where each joint's trapezoid is at that time.
        expected = np.asarray(a) + model_at(delta, speeds, accelerations, way.at * way.duration)
        assert np.abs(way.q - expected).max() < 1e-9
        # No joint moves more than 2° (2 mm) between two samples, and the
        # samples aren't much denser than the straight line's.
        assert np.all(np.abs(np.diff(way.q, axis=0)) <= steps + 1e-12)
        assert path_steps(model, a, b) <= len(way.q) - 1 <= 1.5 * path_steps(model, a, b) + 2


def test_speeds_that_arent_synchronized_are_sampled_too() -> None:
    """A joint that arrives early waits there; the sampling ends (it used to creep by one ulp)."""
    model = CATALOG.load("two_link_arm")
    a, b, speeds, acc = [0.0, 0.0], [1.0, 0.5], [1.0, 1.0], [5.0, 5.0]
    way = trajectory_samples(model, a, b, speeds, acc)
    assert way.duration == pytest.approx(move_time(1.0, 1.0, 5.0), rel=1e-12)
    assert way.q[0].tolist() == a and way.q[-1].tolist() == b
    assert way.at[0] == 0.0 and way.at[-1] == 1.0 and np.all(np.diff(way.at) > 0)
    assert np.abs(way.q - model_at([1.0, 0.5], speeds, acc, way.at * way.duration)).max() < 1e-9
    assert np.all(np.abs(np.diff(way.q, axis=0)) <= REVOLUTE_STEP + 1e-12)
    assert len(way.q) - 1 <= path_steps(model, a, b) + 2  # 1 rad in 2° steps, nothing more
    early = way.at * way.duration >= move_time(0.5, 1.0, 5.0)
    assert np.all(way.q[early, 1] == 0.5)  # the elbow waits at its target


def test_no_move_and_bad_arguments() -> None:
    model = CATALOG.load("two_link_arm")
    acc = [j.limits.acceleration for j in model.moving_joints]
    way = trajectory_samples(model, [0.1, 0.2], [0.1, 0.2], [1.0, 1.0], acc)
    assert way.at.tolist() == [0.0] and way.q.tolist() == [[0.1, 0.2]] and way.duration == 0.0
    # Without acceleration the motion is the straight line, at constant speed.
    line = trajectory_samples(model, [0.0, 0.0], [0.9, -0.3], [0.3, 0.1], [None, None])
    assert line.duration == pytest.approx(3.0)
    assert np.allclose(line.q, line.at[:, None] * np.array([0.9, -0.3]))
    with pytest.raises(ValueError, match="2 moving joints"):
        trajectory_samples(model, [0.0], [0.1], [1.0], [1.0])
    with pytest.raises(ValueError, match="speeds"):
        trajectory_samples(model, [0.0, 0.0], [0.1, 0.1], [1.0], acc)
    with pytest.raises(ValueError, match="must be > 0"):
        trajectory_samples(model, [0.0, 0.0], [0.1, 0.1], [0.0, 1.0], acc)
    with pytest.raises(ValueError, match="must be > 0"):
        trajectory_samples(model, [0.0, 0.0], [0.1, 0.1], [1.0, 1.0], [-1.0, 1.0])
    with pytest.raises(ValueError, match="finite"):
        trajectory_samples(model, [0.0, math.inf], [0.1, 0.1], [1.0, 1.0], acc)


def off_path(points: np.ndarray, times: np.ndarray, curve: np.ndarray, dt: float) -> float:
    """The largest distance of ``points`` (at ``times``) from the densely sampled ``curve``.

    ``curve[k]`` is the model at ``k * dt``. A point lagging the model is near
    where the model was a little earlier: the search looks 0.2 s back and
    0.02 s ahead.
    """
    worst = 0.0
    for p, t in zip(points, times, strict=True):
        lo = max(0, int((t - 0.2) / dt))
        hi = min(len(curve), int((t + 0.02) / dt) + 1)
        worst = max(worst, float(np.min(np.linalg.norm(curve[lo:hi] - p, axis=1))))
    return worst


@pytest.mark.parametrize("robot", sorted(MOVES))
def test_fake_device_follows_the_predicted_path_and_its_lag_is_only_a_delay(robot: str) -> None:
    """Why the check leaves out the motor's lag (module docstring), at full speed."""
    velocities, accelerations = limits(robot)
    for move in MOVES[robot]:
        delta = [DEG(x) for x in move]
        speeds = synchronized_speeds(delta, velocities, accelerations)
        sp, pos, _ = run(delta, speeds, accelerations)
        times = PHYSICS_STEP_S * np.arange(1, len(sp) + 1)
        # The device's trajectory is the model, to a fraction of a degree at every time.
        model = model_at(delta, speeds, accelerations, times)
        assert np.linalg.norm(sp - model, axis=1).max() < DEG(MODEL_BOUND[robot]), move
        # The motor trails it in time (degrees), but stays on the predicted path.
        dt = 0.0002
        curve = model_at(delta, speeds, accelerations, np.arange(0.0, times[-1] + dt, dt))
        lag = np.linalg.norm(pos - sp, axis=1).max()
        assert off_path(pos[::5], times[::5], curve, dt) < DEG(LAG_BOUND), move
        if max(abs(x) for x in move) >= 90:
            assert lag > DEG(1.0), move  # a real delay, not a negligible one


# ---------------------------------------------------------------------------
# In process: the WebSocket API, a two-joint move on FakeDevice
# ---------------------------------------------------------------------------
@pytest.fixture
def app() -> Any:
    return create_app(web_dir=None, hardware=DeviceManager(status_period=None))


@pytest.fixture
def client(app: Any) -> Iterator[TestClient]:
    with TestClient(app) as c:
        yield c


START = (-0.1, 0.0)
"""two_link_arm's measured pose after ``hw.enable`` (FakeDevice at 0, shoulder offset 0.1)."""
TARGET = (1.0, -0.5)


@pytest.mark.parametrize(
    ("speed", "bound"),
    # FakeDevice's model gives 0.34° and 2.52° for this move (``simulate``), plus a
    # little for the two SET_POSITION arriving a physics step apart.
    [(0.25, DEG(0.45)), (1.0, DEG(2.65))],
)
def test_a_two_joint_move_on_fake_device_follows_the_line(
    app: Any, client: TestClient, monkeypatch: pytest.MonkeyPatch, speed: float, bound: float
) -> None:
    with client.websocket_connect("/ws") as ws:
        _, device = two_link(ws, app)
        enable(ws)
        if speed != 0.25:
            assert ask(ws, type="hw.speed", fraction=speed)["speed"] == speed
        # Record every physics step of the device: positions, and who has arrived.
        record: list[tuple[list[float], list[bool]]] = []
        step = SimChannel.step

        def recorded(c: SimChannel, dt: float, following_error_limit: float) -> str | None:
            code = step(c, dt, following_error_limit)
            if c is device.channels[-1]:
                record.append(
                    (
                        [x.pos for x in device.channels],
                        [x.mode == "position" and x.sp == x.target for x in device.channels],
                    )
                )
            return code

        monkeypatch.setattr(SimChannel, "step", recorded)
        start = len(device.received)
        send(ws, type="joints.command", q=list(TARGET))
        until(lambda: len(sent(device, "SET_POSITION", start)) == 2)
        shoulder, elbow = sent(device, "SET_POSITION", start)

        # The vel_max on the wire: the shoulder sets the time, the elbow arrives with it.
        model = CATALOG.load("two_link_arm")
        caps = [speed * velocity_limit(j) for j in model.moving_joints]
        accelerations = [j.limits.acceleration for j in model.moving_joints]
        qd = [shoulder.vel_max / SHOULDER["gear_ratio"], elbow.vel_max / ELBOW["gear_ratio"]]
        delta = [b - a for a, b in zip(START, TARGET, strict=True)]
        assert qd == pytest.approx(synchronized_speeds(delta, caps, accelerations))
        assert qd[0] == pytest.approx(caps[0]) and qd[1] < caps[1]

        until(lambda: bool(record) and all(record[-1][1]), timeout=5.0)
        until(
            lambda: all(
                abs(to_joint(p, **cfg) - q) < 1e-4
                for p, cfg, q in zip(record[-1][0], (SHOULDER, ELBOW), TARGET, strict=True)
            ),
            timeout=1.0,
        )
        monkeypatch.undo()

    points = [[to_joint(p, **SHOULDER), to_joint(e, **ELBOW)] for (p, e), _ in record]
    assert points[0] == pytest.approx(list(START), abs=1e-6)
    assert deviation(points, START, TARGET) <= bound
    arrivals = [next(i for i, (_, done) in enumerate(record) if done[ch]) for ch in (0, 1)]
    assert abs(arrivals[0] - arrivals[1]) * PHYSICS_STEP_S <= 1.0 / TELEMETRY_HZ
    # It follows the path the session checked (P4-H3), at either speed: 0.04° off
    # it here, though the line bound above is 2.65° at 100 %.
    way = trajectory_samples(model, START, TARGET, qd, accelerations)
    dt = 0.0002
    curve = np.asarray(START) + model_at(
        delta, qd, accelerations, np.arange(0.0, way.duration + dt, dt)
    )
    off = max(float(np.linalg.norm(curve - p, axis=1).min()) for p in np.asarray(points)[::5])
    assert off < DEG(LAG_BOUND)
