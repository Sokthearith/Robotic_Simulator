"""display.paths: the demo trajectories in the robot description."""

from __future__ import annotations

from pathlib import Path

import pytest

from robotic_simulator.model import RobotCatalog, RobotDescriptionError, load_robot_text

ROBOTS = Path(__file__).resolve().parents[2] / "robots"
ARM = (ROBOTS / "two_link_arm.yaml").read_text(encoding="utf-8")


def with_paths(block: str) -> str:
    return ARM.replace("display:\n", "display:\n  paths:\n" + block, 1)


def test_the_v4_robots_have_all_three_paths() -> None:
    for name in ("articulated", "scara"):
        paths = RobotCatalog(ROBOTS).load(name).display.paths
        assert paths.lissajous and paths.circle and paths.box


def test_paths_are_optional_and_served_as_null() -> None:
    model = load_robot_text(ARM, filename="robots/two_link_arm.yaml")
    assert model.to_json()["display"]["paths"] == {"lissajous": None, "circle": None, "box": None}


def test_units_are_parsed() -> None:
    model = load_robot_text(
        with_paths('    circle: {center: ["300mm", 0, "15cm"], radius: "50mm"}\n'),
        filename="robots/two_link_arm.yaml",
    )
    circle = model.display.paths.circle
    assert circle is not None
    assert circle.center == pytest.approx((0.3, 0.0, 0.15))
    assert circle.radius == pytest.approx(0.05)


@pytest.mark.parametrize(
    ("block", "message"),
    [
        (
            "    box: {a: [0, 0.3], b: [0.3, 0], z_high: 0.1, z_low: 0.2}\n",
            "z_low must be below z_high",
        ),
        ("    circle: {center: [0.3, 0, 0.15], radius: 0}\n", "radius must be positive"),
        (
            "    lissajous: {center: [0, 0, 0], amplitude: [1, 1, 1], frequency: [1, -2, 3]}\n",
            "frequencies must be 0 or more",
        ),
        ("    spiral: {center: [0, 0, 0]}\n", "spiral"),
    ],
)
def test_bad_paths_are_reported(block: str, message: str) -> None:
    with pytest.raises(RobotDescriptionError) as exc:
        load_robot_text(with_paths(block), filename="robots/two_link_arm.yaml")
    assert message in str(exc.value)
