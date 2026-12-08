"""The ``capsule`` collision shape (ADR-0021, P7-T7): its inside test, its samples,
and a capsule against every other shape, through the real check.
"""

from __future__ import annotations

import statistics
import time
from pathlib import Path

import numpy as np
import pytest

from robotic_simulator.collision import check
from robotic_simulator.collision.shapes import COLL_TOL, Capsule, inside, sample_shape
from robotic_simulator.kinematics import forward_kinematics
from robotic_simulator.model.loader import load_robot, load_robot_text


def test_inside_is_the_distance_to_the_segment() -> None:
    capsule = Capsule(r=0.03, hy=0.1)
    rng = np.random.default_rng(1)
    points = rng.uniform(-0.2, 0.2, (5000, 3))
    dy = np.maximum(np.abs(points[:, 1]) - 0.1, 0.0)
    distance = np.sqrt(points[:, 0] ** 2 + dy**2 + points[:, 2] ** 2)
    assert np.array_equal(inside(capsule, points), distance < 0.03 - COLL_TOL)
    assert inside(capsule, np.zeros((1, 3)))[0]


@pytest.mark.parametrize("capsule", [Capsule(0.03, 0.1), Capsule(0.05, 0.0), Capsule(0.01, 0.3)])
def test_samples_lie_on_the_surface_and_cover_it(capsule: Capsule) -> None:
    samples = sample_shape(capsule)
    dy = np.maximum(np.abs(samples[:, 1]) - capsule.hy, 0.0)
    distance = np.sqrt(samples[:, 0] ** 2 + dy**2 + samples[:, 2] ** 2)
    assert distance == pytest.approx(capsule.r, abs=1e-6)
    assert samples[:, 1].max() == pytest.approx(capsule.hy + capsule.r, abs=1e-6)  # both poles
    assert samples[:, 1].min() == pytest.approx(-capsule.hy - capsule.r, abs=1e-6)
    # No point of the surface is farther than a sample step from a sample.
    rng = np.random.default_rng(2)
    u = rng.normal(size=(300, 3))
    u /= np.linalg.norm(u, axis=1, keepdims=True)
    surface = u * capsule.r
    surface[:, 1] += np.sign(u[:, 1]) * capsule.hy
    gaps = np.min(np.linalg.norm(surface[:, None] - samples[None], axis=2), axis=1)
    assert gaps.max() < 0.012


# A capsule on the base, and a moving link along +X carrying the other shape.
OTHER = {
    "box": "{shape: box, size: [0.06, 0.06, 0.06]}",
    "cylinder": "{shape: cylinder, radius: 0.03, length: 0.08}",
    "sphere": "{shape: sphere, radius: 0.03}",
    "hull": "{shape: hull, r1: 0.03, r2: 0.02, length: 0.1, thickness: 0.02,"
    " origin: {xyz: [-0.05, 0, 0]}}",
    "capsule": "{shape: capsule, radius: 0.03, length: 0.08, origin: {rpy: [90deg, 0, 0]}}",
}  # fmt: skip


def pair_robot(other: str) -> str:
    return f"""schema: robot-description/0.2
name: pair
base_link: base
links:
  - name: base
    visuals:
      - {{name: post, shape: capsule, radius: 0.04, length: 0.2, origin: {{xyz: [0, 0, 0.3]}}}}
  - name: slider
    visuals:
      - {{name: other, {OTHER[other][1:-1]}}}
joints:
  - {{name: x, type: prismatic, parent: base, child: slider, origin: {{xyz: [0, 0, 0.3]}},
     axis: [1, 0, 0], limits: {{lower: -1, upper: 1}}}}
end_effectors: [{{name: tip, parent: slider}}]
collision: {{ignore_adjacent: false}}
"""


@pytest.mark.parametrize("other", list(OTHER))
def test_a_capsule_touches_every_shape_only_when_they_overlap(other: str) -> None:
    model = load_robot_text(pair_robot(other))
    touching = [
        x for x in np.linspace(0.0, 0.3, 61) if not check(model, forward_kinematics(model, [x])).ok
    ]
    assert touching, "the shapes overlap at x = 0"
    assert touching[0] == 0.0
    # They part once the slider's shape is past the post's radius (0.04) plus how far
    # the shape reaches back (0.03; the hull from x = -0.08), give or take the
    # tolerance and a step.
    reach = 0.08 if other == "hull" else 0.03
    assert max(touching) == pytest.approx(0.04 + reach, abs=0.006)


def test_a_capsule_touches_the_floor() -> None:
    model = load_robot_text(pair_robot("capsule"))
    joint_at = "origin: {xyz: [0, 0, 0.3]},\n"
    low = load_robot_text(pair_robot("capsule").replace(joint_at, "origin: {xyz: [0, 0, 0.02]},\n"))
    assert check(model, forward_kinematics(model, [0.5])).ok
    pairs = check(low, forward_kinematics(low, [0.5])).pairs
    assert [(p.a, p.b) for p in pairs] == [("other", "floor")]


def test_a_capsule_robots_check_stays_fast() -> None:
    """As fast as the 6-DOF arm's (test_collision.py: median under 5 ms)."""
    model = load_robot(Path(__file__).parent / "data" / "robots_v02" / "gripper_arm.yaml")
    fk = forward_kinematics(model, [0.3, 1.2, 0.01])
    check(model, fk)  # build the plan once
    times = []
    for _ in range(50):
        t0 = time.perf_counter()
        check(model, fk)
        times.append(time.perf_counter() - t0)
    assert statistics.median(times) < 0.005
