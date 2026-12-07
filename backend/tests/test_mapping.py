"""Joint ⇄ actuator mapping (docs/HARDWARE_ABSTRACTION.md §4)."""

from __future__ import annotations

import math
import random

import pytest

from robotic_simulator.hardware.mapping import (
    ActuatorLimits,
    ChannelKey,
    ChannelMapping,
    JointMapping,
    RobotMapping,
)

TOL = 1e-12


def random_mapping(rng: random.Random) -> JointMapping:
    gear = 10 ** rng.uniform(-2, 3) * rng.choice((1, -1))  # 0.01 to 1000, both signs
    return JointMapping(gear, rng.choice((1, -1)), rng.uniform(-math.pi, math.pi))


# ----- one joint ---------------------------------------------------------------
def test_round_trip_over_10000_random_values() -> None:
    rng = random.Random(20261207)
    directions = set()
    for _ in range(10_000):
        m = random_mapping(rng)
        directions.add(m.direction)
        q = rng.uniform(-2 * math.pi, 2 * math.pi)  # rad, or m for a linear joint
        assert abs(m.to_joint(m.to_actuator(q)) - q) <= TOL
        qd = rng.uniform(-20, 20)
        assert abs(m.velocity_to_joint(m.velocity_to_actuator(qd)) - qd) <= TOL
    assert directions == {1, -1}


def test_formula() -> None:
    m = JointMapping(gear_ratio=5.18, direction=-1, zero_offset=0.25)
    assert m.to_actuator(1.0) == pytest.approx((1.0 + 0.25) * -1 * 5.18)
    assert m.to_joint(-6.475) == pytest.approx(-6.475 / (-1 * 5.18) - 0.25)
    assert m.velocity_to_actuator(2.0) == pytest.approx(-10.36)  # no offset on velocities
    assert m.scale == -5.18


def test_identity_by_default() -> None:
    m = JointMapping()
    assert (m.to_actuator(0.3), m.to_joint(0.3)) == (0.3, 0.3)


def test_limits_direction_minus_one_swaps_min_and_max() -> None:
    m = JointMapping(gear_ratio=2.0, direction=-1, zero_offset=0.1)
    lim = m.limits_to_actuator(-1.0, 2.0, velocity=3.0, acceleration=4.0)
    assert lim.min == pytest.approx((2.0 + 0.1) * -2.0)  # the joint's upper end
    assert lim.max == pytest.approx((-1.0 + 0.1) * -2.0)  # the joint's lower end
    assert (lim.vel, lim.acc) == (6.0, 8.0)  # magnitudes: scaled by |gear|
    assert m.to_joint(lim.min) == pytest.approx(2.0)
    assert m.to_joint(lim.max) == pytest.approx(-1.0)


def test_limits_negative_gear_also_swaps() -> None:
    lim = JointMapping(gear_ratio=-3.0).limits_to_actuator(0.0, 1.0, 1.0, 2.0)
    assert lim == ActuatorLimits(min=-3.0, max=0.0, vel=3.0, acc=6.0)


def test_limits_direction_one() -> None:
    lim = JointMapping(gear_ratio=5.0, zero_offset=-0.5).limits_to_actuator(-1.0, 1.0)
    assert lim == ActuatorLimits(min=-7.5, max=2.5, vel=None, acc=None)


def test_limits_linear_joint() -> None:
    # A prismatic joint: 0 to 150 mm, driven backwards, zero 10 mm below the bottom.
    m = JointMapping(gear_ratio=1.0, direction=-1, zero_offset=0.010)
    lim = m.limits_to_actuator(0.0, 0.150, velocity=0.05, acceleration=0.5)
    assert lim.min == pytest.approx(-0.160)
    assert lim.max == pytest.approx(-0.010)
    assert (lim.vel, lim.acc) == (0.05, 0.5)
    # A lead screw in m per m (here 2:1): the stroke doubles on the actuator side.
    lim = JointMapping(gear_ratio=2.0).limits_to_actuator(0.0, 0.150, 0.05)
    assert (lim.min, lim.max, lim.vel) == (0.0, pytest.approx(0.3), pytest.approx(0.1))


@pytest.mark.parametrize(
    ("kwargs", "message"),
    [
        ({"gear_ratio": 0}, "gear_ratio can't be 0"),
        ({"gear_ratio": math.inf}, "gear_ratio must be a finite number"),
        ({"gear_ratio": math.nan}, "gear_ratio must be a finite number"),
        ({"direction": 0}, "direction must be 1 or -1"),
        ({"direction": 2}, "direction must be 1 or -1"),
        ({"direction": True}, "direction must be 1 or -1"),
        ({"zero_offset": math.nan}, "zero_offset must be a finite number"),
        ({"zero_offset": "10deg"}, "zero_offset must be a number"),
    ],
)
def test_invalid_mapping_is_refused(kwargs: dict[str, object], message: str) -> None:
    with pytest.raises(ValueError, match=message):
        JointMapping(**kwargs)  # type: ignore[arg-type]


@pytest.mark.parametrize(
    ("args", "message"),
    [
        ((1.0, -1.0), "lower .* must not be above upper"),
        ((0.0, 1.0, 0.0), "velocity must be greater than 0"),
        ((0.0, 1.0, 1.0, -2.0), "acceleration must be greater than 0"),
        ((0.0, math.inf), "upper must be a finite number"),
    ],
)
def test_invalid_limits_are_refused(args: tuple[float, ...], message: str) -> None:
    with pytest.raises(ValueError, match=message):
        JointMapping().limits_to_actuator(*args)


def test_mapping_is_frozen() -> None:
    m = JointMapping(2.0)
    with pytest.raises(AttributeError):
        m.gear_ratio = 3.0  # type: ignore[misc]


# ----- a whole robot -------------------------------------------------------------
def robot() -> RobotMapping:
    return RobotMapping(
        joint_order=("q1", "q2", "q3"),
        channels=(
            ChannelMapping("q3", "arm", 1, JointMapping(2.0, -1, 0.0)),
            ChannelMapping("q1", "arm", 0, JointMapping(5.0, 1, 0.1)),
        ),
    )


def test_robot_mapping_order_and_lookup() -> None:
    r = robot()
    assert r.mapped == ("q1", "q3")  # sorted into joint order
    assert r.unmapped == ("q2",)
    assert r.devices == ("arm",)
    assert r.for_joint("q3") == ChannelMapping("q3", "arm", 1, JointMapping(2.0, -1, 0.0))
    assert r.for_joint("q2") is None
    assert r.for_channel("arm", 0) is not None and r.for_channel("arm", 0).joint == "q1"
    assert r.for_channel("arm", 7) is None


def test_robot_vectors_to_channels_and_back() -> None:
    r = robot()
    q = (0.2, 0.7, -0.4)
    act = r.positions_to_actuators(q)
    assert act == {
        ChannelKey("arm", 0): pytest.approx((0.2 + 0.1) * 5.0),
        ChannelKey("arm", 1): pytest.approx(0.8),
    }
    # q2 is unmapped: it keeps its fallback value
    back = r.positions_to_joints(act, fallback=(9.0, 0.7, 9.0))
    assert back == pytest.approx(q, abs=TOL)
    qd = r.velocities_to_actuators((1.0, 2.0, 3.0))
    assert qd == {("arm", 0): 5.0, ("arm", 1): -6.0}
    assert r.velocities_to_joints(qd, fallback=(0.0, 0.0, 0.0)) == (1.0, 0.0, 3.0)


def test_robot_missing_value_needs_a_fallback() -> None:
    with pytest.raises(ValueError, match=r"no value for joint\(s\) \['q2'\]"):
        robot().positions_to_joints({("arm", 0): 0.0, ("arm", 1): 0.0})
    with pytest.raises(ValueError, match="q3"):  # a channel without a reading
        robot().positions_to_joints({("arm", 0): 0.0}, fallback=None)


def test_robot_limits() -> None:
    lims = robot().limits_to_actuators(
        lower=(-1.0, -2.0, -0.5),
        upper=(1.0, 2.0, 0.5),
        velocity=(1.0, None, 2.0),
        acceleration=None,
    )
    assert lims[ChannelKey("arm", 0)] == ActuatorLimits(
        min=pytest.approx(-4.5), max=pytest.approx(5.5), vel=5.0, acc=None
    )
    assert lims[ChannelKey("arm", 1)] == ActuatorLimits(min=-1.0, max=1.0, vel=4.0, acc=None)


def test_robot_wrong_vector_length() -> None:
    with pytest.raises(ValueError, match="q has 2 values; the robot has 3 joints"):
        robot().positions_to_actuators((0.0, 0.0))
    with pytest.raises(ValueError, match="fallback has 1 values"):
        robot().positions_to_joints({}, fallback=(0.0,))


@pytest.mark.parametrize(
    ("channels", "message"),
    [
        ((ChannelMapping("q9", "arm", 0),), "'q9' is not in the joint order"),
        (
            (ChannelMapping("q1", "arm", 0), ChannelMapping("q1", "arm", 1)),
            "joint 'q1' is mapped twice",
        ),
        (
            (ChannelMapping("q1", "arm", 0), ChannelMapping("q2", "arm", 0)),
            "channel 0 of 'arm' drives both 'q1' and 'q2'",
        ),
    ],
)
def test_robot_mapping_refuses(channels: tuple[ChannelMapping, ...], message: str) -> None:
    with pytest.raises(ValueError, match=message):
        RobotMapping(("q1", "q2"), channels)


def test_same_channel_number_on_two_devices_is_fine() -> None:
    r = RobotMapping(("q1", "q2"), (ChannelMapping("q1", "a", 0), ChannelMapping("q2", "b", 0)))
    assert r.devices == ("a", "b")
