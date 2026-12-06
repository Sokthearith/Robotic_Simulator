"""SimulatedJoints: velocity-limited, synchronised moves; clamping; stop."""

from __future__ import annotations

import math
from dataclasses import replace

import pytest

from robotic_simulator.joints import DEFAULT_VELOCITY, SimulatedJoints, clamp_to_limits
from robotic_simulator.model import RobotCatalog, RobotModel
from robotic_simulator.model.robot import Limits

DEG = math.radians


class Clock:
    def __init__(self, t: float = 0.0) -> None:
        self.t = t

    def __call__(self) -> float:
        return self.t


@pytest.fixture(scope="module")
def arm() -> RobotModel:
    # shoulder 120 deg/s, elbow 180 deg/s, both limited to +-150 deg; home (0, 45 deg)
    return RobotCatalog().load("two_link_arm")


@pytest.fixture(scope="module")
def scara() -> RobotModel:
    return RobotCatalog().load("scara")  # no velocity limits in the file


@pytest.fixture
def clock() -> Clock:
    return Clock()


def test_starts_at_home_and_at_rest(arm: RobotModel) -> None:
    st = SimulatedJoints(arm, clock=Clock(5.0)).read()
    assert st.q == pytest.approx(arm.home)
    assert st.q_cmd == st.q
    assert st.qd == (0.0, 0.0)
    assert not st.moving
    assert st.t == 5.0


def test_a_move_takes_as_long_as_the_slowest_joint_needs(arm: RobotModel, clock: Clock) -> None:
    j = SimulatedJoints(arm, clock=clock, q0=(0.0, 0.0))
    j.command((DEG(60), DEG(30)))
    # The shoulder needs 60/120 = 0.5 s, the elbow only 30/180 s: 0.5 s it is.
    clock.t = 0.25
    half = j.read()
    assert half.q == pytest.approx((DEG(30), DEG(15)))
    assert half.qd == pytest.approx((DEG(120), DEG(60)))
    assert half.moving
    clock.t = 0.5
    done = j.read()
    assert done.q == pytest.approx((DEG(60), DEG(30)))
    assert not done.moving


def test_no_joint_exceeds_its_velocity_limit(arm: RobotModel, clock: Clock) -> None:
    j = SimulatedJoints(arm, clock=clock, q0=(0.0, 0.0))
    j.command((DEG(10), DEG(-150)))
    vmax = [jt.limits.velocity for jt in arm.moving_joints]
    for k in range(20):
        clock.t = k * 0.05
        qd = j.read().qd
        assert all(abs(v) <= lim + 1e-12 for v, lim in zip(qd, vmax, strict=True))


def test_qd_max_caps_the_speed(arm: RobotModel, clock: Clock) -> None:
    j = SimulatedJoints(arm, clock=clock, q0=(0.0, 0.0))
    j.command((DEG(60), 0.0), qd_max=(DEG(30), DEG(1000)))  # 25 % of 120 deg/s
    clock.t = 1.0
    assert j.read().q[0] == pytest.approx(DEG(30))
    with pytest.raises(ValueError, match="positive"):
        j.command((0.0, 0.0), qd_max=(0.0, 1.0))


def test_a_new_command_starts_from_where_the_joints_are(arm: RobotModel, clock: Clock) -> None:
    j = SimulatedJoints(arm, clock=clock, q0=(0.0, 0.0))
    j.command((DEG(60), 0.0))
    clock.t = 0.25
    here = j.read().q
    j.command((0.0, 0.0))  # turn back half way
    assert j.read().q == pytest.approx(here)
    clock.t = 0.5
    assert j.read().q == pytest.approx((0.0, 0.0))


def test_commands_are_clamped_to_the_limits(arm: RobotModel, clock: Clock) -> None:
    j = SimulatedJoints(arm, clock=clock)
    accepted = j.command((10.0, -10.0))
    assert accepted == pytest.approx((DEG(150), -DEG(150)))
    clock.t = 100.0
    assert j.read().q == pytest.approx((DEG(150), -DEG(150)))


def test_stop_holds_the_current_position(arm: RobotModel, clock: Clock) -> None:
    j = SimulatedJoints(arm, clock=clock, q0=(0.0, 0.0))
    j.command((DEG(60), 0.0))
    clock.t = 0.25
    j.stop()
    clock.t = 1.0
    st = j.read()
    assert st.q == pytest.approx((DEG(30), 0.0))
    assert st.q_cmd == st.q
    assert not st.moving


def test_wrong_length_is_refused(arm: RobotModel) -> None:
    j = SimulatedJoints(arm)
    with pytest.raises(ValueError, match="expected 2"):
        j.command((0.0,))
    with pytest.raises(ValueError, match="expected 2"):
        j.command((0.0, 0.0), qd_max=(1.0,))


def test_joints_without_a_velocity_limit_use_the_defaults(scara: RobotModel, clock: Clock) -> None:
    j = SimulatedJoints(scara, clock=clock)
    start = j.read().q
    target = list(start)
    target[0] += 1.0  # rad, revolute
    target[2] = start[2] - 0.1  # m, the prismatic Z axis (moves down)
    j.command(target)
    clock.t = 0.01
    qd = j.read().qd
    duration = max(1.0 / DEFAULT_VELOCITY["angular"], 0.1 / DEFAULT_VELOCITY["linear"])
    assert qd[0] == pytest.approx(1.0 / duration)
    assert qd[2] == pytest.approx(-0.1 / duration)


def test_clamp_leaves_continuous_joints_alone(scara: RobotModel) -> None:
    # Turn the tool roll into an endless (continuous) joint.
    joints = tuple(
        replace(j, type="continuous", limits=Limits()) if j.name == "tool_roll" else j
        for j in scara.joints
    )
    model = replace(scara, joints=joints)
    clamped = clamp_to_limits(model, (100.0, 100.0, 100.0, 100.0))
    assert clamped[3] == 100.0
    assert clamped[:3] == pytest.approx((DEG(135), DEG(140), 0.3))
