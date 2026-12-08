"""motion/: profiles, synchronised joint moves and straight-line moves (ADR-0030).

Done when A (docs/PLAN-phase-7.md): joint moves respect the velocity and
acceleration limits (to 1e-9) and every joint arrives together; a linear
move keeps the tool within 0.1 mm of the line, on 20 random reachable
segments of ``articulated`` and ``dh_6dof``; a failing line says why and how
far it got, never NaN.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from robotic_simulator.kinematics.fk import forward_kinematics
from robotic_simulator.kinematics.ik import solve_ik
from robotic_simulator.model import RobotCatalog, RobotModel
from robotic_simulator.motion import (
    LinearFailure,
    Plan,
    Shape,
    concat,
    duration,
    hold,
    joint_move,
    linear_move,
    motion_limits,
)

CATALOG = RobotCatalog()
REL = 1e-9


def model(name: str) -> RobotModel:
    return CATALOG.load(name)


def random_inside(m: RobotModel, rng: np.random.Generator) -> np.ndarray:
    lo = np.array([j.limits.lower for j in m.moving_joints], dtype=float)
    hi = np.array([j.limits.upper for j in m.moving_joints], dtype=float)
    return lo + rng.random(len(lo)) * (hi - lo)


# ---------------------------------------------------------------------------
# Profiles
# ---------------------------------------------------------------------------
@pytest.mark.parametrize("shape", [Shape("quintic"), Shape("trapezoid", 0.2), Shape("trapezoid")])
def test_a_profile_goes_from_rest_to_rest(shape: Shape) -> None:
    tau = np.linspace(0.0, 1.0, 20001)
    s, ds, dds = shape.s(tau), shape.ds(tau), shape.dds(tau)
    assert s[0] == 0.0 and s[-1] == pytest.approx(1.0, abs=1e-12)
    assert ds[0] == 0.0 and ds[-1] == pytest.approx(0.0, abs=1e-12)
    assert np.all(np.diff(s) >= -1e-15)
    # ds is the derivative of s, dds of ds, and the peaks are the documented ones.
    assert np.gradient(s, tau)[1:-1] == pytest.approx(ds[1:-1], abs=1e-3)
    assert ds.max() == pytest.approx(shape.peak_speed, rel=1e-6)
    assert np.abs(dds).max() == pytest.approx(shape.peak_accel, rel=1e-3)


def test_one_joint_trapezoid_is_the_textbook_one() -> None:
    # d = 2, v = 1, a = 2: ramp 0.5 s, cruise 1.5 s, T = d/v + v/a = 2.5 s.
    t, shape = duration("trapezoid", [2.0], [1.0], [2.0])
    assert t == pytest.approx(2.5) and shape.f == pytest.approx(0.2)
    # A short move never reaches the speed: a triangle, T = 2 sqrt(d/a).
    t, shape = duration("trapezoid", [0.1], [1.0], [2.0])
    assert t == pytest.approx(2 * math.sqrt(0.05)) and shape.f == 0.5
    t, shape = duration("quintic", [2.0], [1.0], [2.0])
    assert t == pytest.approx(max(15 / 8 * 2, math.sqrt(10 / math.sqrt(3) * 1.0)))


# ---------------------------------------------------------------------------
# Joint moves
# ---------------------------------------------------------------------------
@pytest.mark.parametrize("name", ["articulated", "dh_6dof", "scara", "two_link_arm"])
@pytest.mark.parametrize("profile", ["trapezoid", "quintic"])
def test_joint_moves_respect_the_limits_and_arrive_together(name: str, profile: str) -> None:
    m = model(name)
    rng = np.random.default_rng(1)
    for _ in range(10):
        a, b = random_inside(m, rng), random_inside(m, rng)
        speed = float(rng.uniform(0.1, 1.0))
        plan = joint_move(m, a, b, speed, profile)  # type: ignore[arg-type]
        v, acc = motion_limits(m, speed)
        assert np.all(np.abs(plan.qd) <= v * (1 + REL))
        qdd = np.diff(plan.qd, axis=0) / np.diff(plan.t)[:, None]
        assert np.all(np.abs(qdd) <= acc * (1 + REL))
        # Not needlessly slow: some joint uses all of its speed or acceleration.
        delta = np.abs(b - a)
        t, shape = duration(profile, delta, v, acc)  # type: ignore[arg-type]
        assert plan.duration == pytest.approx(t)
        peak_v = delta * shape.peak_speed / t / v
        peak_a = delta * shape.peak_accel / t**2 / acc
        assert max(peak_v.max(), peak_a.max()) == pytest.approx(1.0, rel=1e-9)
        assert peak_v.max() <= 1 + REL and peak_a.max() <= 1 + REL
        # Together: every joint has done the same fraction of its move at every sample,
        # starts at rest and stops at rest exactly at the target.
        progress = (plan.q - a) / (b - a)
        assert np.allclose(progress, progress[:, :1], atol=1e-9)
        assert np.array_equal(plan.q[0], a) and np.array_equal(plan.q[-1], b)
        assert np.all(plan.qd[0] == 0) and np.allclose(plan.qd[-1], 0, atol=1e-12)
        assert plan.t[0] == 0 and np.all(np.diff(plan.t) > 0)


def test_no_move_is_one_sample_and_a_dwell_holds() -> None:
    m = model("two_link_arm")
    plan = joint_move(m, [0.1, 0.2], [0.1, 0.2])
    assert plan.duration == 0.0 and len(plan.t) == 1
    whole = concat([joint_move(m, [0, 0], [0.5, 0.2]), hold([0.5, 0.2], 1.0)])
    first = joint_move(m, [0, 0], [0.5, 0.2]).duration
    assert whole.duration == pytest.approx(first + 1.0)
    q, qd = whole.sample(first + 0.5)
    assert q == pytest.approx([0.5, 0.2]) and qd == pytest.approx([0, 0])
    assert np.all(np.diff(whole.t) > 0)


def test_speed_scales_velocity_and_acceleration() -> None:
    m = model("two_link_arm")
    full = joint_move(m, [0, 0], [1.0, -0.5], 1.0)
    half = joint_move(m, [0, 0], [1.0, -0.5], 0.5)
    assert half.duration == pytest.approx(full.duration * 2)  # v/2 and a/4: twice the time
    for t in np.linspace(0, full.duration, 7):  # the same move, slower
        assert half.sample(2 * t)[0] == pytest.approx(full.sample(t)[0], abs=1e-4)
    with pytest.raises(ValueError):
        joint_move(m, [0, 0], [1.0, 0], 0.0)
    with pytest.raises(ValueError):
        joint_move(m, [0, 0], [1.0], 1.0)


# ---------------------------------------------------------------------------
# Linear moves
# ---------------------------------------------------------------------------
def _reachable_segments(m: RobotModel, count: int) -> list[tuple[tuple[float, ...], ...]]:
    """``count`` (start, end) joint vectors whose tool points IK reaches, with a
    straight line between them that IK follows (the lines that fail are skipped)."""
    ee = m.end_effectors[0].name
    home = forward_kinematics(m, m.home).end_effectors[ee][:3, 3]
    rng = np.random.default_rng(42)
    out = []
    while len(out) < count:
        p0 = home + rng.uniform(-0.12, 0.12, 3)
        p1 = home + rng.uniform(-0.12, 0.12, 3)
        r0 = solve_ik(m, p0, m.home, ee)
        r1 = solve_ik(m, p1, r0.q, ee)
        if r0.ok and r1.ok and not isinstance(linear_move(m, r0.q, r1.q, ee), LinearFailure):
            out.append((r0.q, r1.q))
    return out


def _off_line(points: np.ndarray, a: np.ndarray, b: np.ndarray) -> np.ndarray:
    d = b - a
    u = np.clip((points - a) @ d / max(float(d @ d), 1e-30), 0.0, 1.0)
    return np.linalg.norm(points - (a + u[:, None] * d), axis=1)


@pytest.mark.parametrize("name", ["articulated", "dh_6dof"])
def test_a_linear_move_keeps_the_tool_on_the_line(name: str) -> None:
    m = model(name)
    ee = m.end_effectors[0].name
    segments = _reachable_segments(m, 20)
    for q0, q1 in segments:
        plan = linear_move(m, q0, q1, ee, speed=0.8, profile="quintic")
        assert isinstance(plan, Plan)
        a = forward_kinematics(m, q0).end_effectors[ee][:3, 3]
        b = forward_kinematics(m, q1).end_effectors[ee][:3, 3]
        # Every sample, and points between samples, as the player interpolates them.
        times = np.linspace(0.0, plan.duration, 4 * len(plan.t))
        tool = np.array(
            [forward_kinematics(m, plan.sample(t)[0]).end_effectors[ee][:3, 3] for t in times]
        )
        assert _off_line(tool, a, b).max() <= 1e-4
        assert np.linalg.norm(tool[-1] - b) <= 1e-4
        v, _ = motion_limits(m, 0.8)
        assert np.all(np.abs(plan.qd) <= v * (1 + REL))
        assert np.all(np.isfinite(plan.q))


def test_a_line_out_of_reach_fails_with_the_reason_and_the_distance_done() -> None:
    m = model("two_link_arm")  # links 0.30 + 0.25 m: nothing within 0.05 m of the axis
    ee = m.end_effectors[0].name
    r0 = solve_ik(m, (0.35, 0.2, 0.15), m.home, ee)
    r1 = solve_ik(m, (-0.35, -0.2, 0.15), r0.q, ee)
    assert r0.ok and r1.ok
    failed = linear_move(m, r0.q, r1.q, ee)
    assert isinstance(failed, LinearFailure)
    a = forward_kinematics(m, r0.q).end_effectors[ee][:3, 3]
    b = forward_kinematics(m, r1.q).end_effectors[ee][:3, 3]
    assert 0.0 < failed.done < float(np.linalg.norm(b - a))
    assert math.isfinite(failed.done)
    assert any(w in failed.reason for w in ("reach", "limit", "flip"))
    assert f"{failed.done:.3f} m" in failed.reason


def test_a_linear_move_without_motion_is_still() -> None:
    m = model("articulated")
    plan = linear_move(m, m.home, m.home)
    assert isinstance(plan, Plan) and plan.duration == 0.0
