"""The backend interference check (Phase 2, P2-T7).

- On the v4 joint sweep it finds v4's colliding pairs, with v4's counts
  (``legacy/v4/robot_visualizer_4_selftest.json``).
- At the poses in ``golden/v4_interference.json`` (recorded from the browser
  check by ``frontend/tests/unit/v4Interference.test.ts``) it finds exactly
  the browser's pairs, in the same order, for every robot file.
- The ``collision`` block options and the floor work as documented.
"""

from __future__ import annotations

import dataclasses
import itertools
import json
import random
import statistics
import time
from collections import Counter
from pathlib import Path

import numpy as np
import pytest

from robotic_simulator.collision import FLOOR, CollisionReport, check, collision_parts
from robotic_simulator.collision.shapes import Box, Cyl, Hole, Hull, Sphere, inside, sample_shape
from robotic_simulator.kinematics.fk import FkResult, forward_kinematics
from robotic_simulator.model import RobotCatalog, RobotModel
from robotic_simulator.model.robot import Origin

ROOT = Path(__file__).resolve().parents[2]
CATALOG = RobotCatalog(ROOT / "robots")
V4_REPORT = json.loads((ROOT / "legacy/v4/robot_visualizer_4_selftest.json").read_text("utf-8"))
BASELINE = json.loads((Path(__file__).parent / "golden/v4_interference.json").read_text("utf-8"))


def pairs_at(model: RobotModel, q: list[float] | tuple[float, ...]) -> list[tuple[str, str]]:
    return [(p.a, p.b) for p in check(model, forward_kinematics(model, q)).pairs]


# ---------------------------------------------------------------------------
# Against v4 and the browser
# ---------------------------------------------------------------------------
@pytest.mark.parametrize("name", ["articulated", "scara"])
def test_v4_sweep_finds_the_v4_pairs_and_counts(name: str) -> None:
    model = CATALOG.load(name)
    ref = V4_REPORT["robots"][name]
    counts: Counter[str] = Counter()
    poses = 0
    for q in itertools.product(*model.collision.sweep):
        for a, b in pairs_at(model, q):
            counts[f"{a} <-> {b}"] += 1
        poses += 1
    assert poses == ref["sweep_poses"]
    assert len(collision_parts(model)) == ref["parts"]
    assert dict(counts) == {k: v["count"] for k, v in ref["sweep_hits"].items()}
    # 17 pair types for the arm, none for the SCARA (the v4 baseline)
    assert len(counts) == {"articulated": 17, "scara": 0}[name]


@pytest.mark.parametrize("name", sorted(BASELINE))
def test_same_pairs_as_the_browser_check(name: str) -> None:
    model = CATALOG.load(name)
    ref = BASELINE[name]
    assert [p.name for p in collision_parts(model)] == ref["parts"]
    assert len(ref["poses"]) >= 500
    wrong = [
        (k, pose["hits"], got)
        for k, pose in enumerate(ref["poses"])
        if (got := [list(p) for p in pairs_at(model, pose["q"])]) != pose["hits"]
    ]
    assert wrong == []


def test_the_baseline_covers_contacts() -> None:
    poses = BASELINE["articulated"]["poses"]
    assert sum(1 for p in poses if p["hits"]) >= 20


@pytest.mark.parametrize("name", sorted(BASELINE))
def test_every_robot_is_clear_at_home(name: str) -> None:
    model = CATALOG.load(name)
    report = check(model, forward_kinematics(model, model.home))
    assert report.ok
    assert report.to_json() == {"ok": True, "pairs": []}


def test_a_check_of_the_6dof_arm_is_fast() -> None:
    model = CATALOG.load("articulated")
    rng = random.Random(7)
    lows = [j.limits.lower for j in model.moving_joints]
    highs = [j.limits.upper for j in model.moving_joints]
    fks = [
        forward_kinematics(model, [rng.uniform(lo, hi) for lo, hi in zip(lows, highs, strict=True)])
        for _ in range(200)
    ]
    check(model, fks[0])  # build the per-model plan
    times = []
    for fk in fks:
        t0 = time.perf_counter()
        check(model, fk)
        times.append(time.perf_counter() - t0)
    assert statistics.median(times) < 0.005


# ---------------------------------------------------------------------------
# The collision block
# ---------------------------------------------------------------------------
def _overlapping_arm(**collision: object) -> RobotModel:
    """two_link_arm with the elbow lowered so the fore plate sits inside the upper plate."""
    base = CATALOG.load("two_link_arm")
    joints = tuple(
        dataclasses.replace(j, origin=Origin(xyz=(0.3, 0.0, 0.0))) if j.name == "elbow" else j
        for j in base.joints
    )
    return dataclasses.replace(
        base, joints=joints, collision=dataclasses.replace(base.collision, **collision)
    )


def test_adjacent_links_are_skipped_unless_asked() -> None:
    assert pairs_at(_overlapping_arm(ignore_adjacent=True), [0.0, 0.0]) == []
    report = check(m := _overlapping_arm(ignore_adjacent=False), forward_kinematics(m, [0.0, 0.0]))
    assert [(p.a, p.b, p.link_a, p.link_b) for p in report.pairs] == [
        ("upper plate", "fore plate", "upper_link", "fore_link")
    ]
    assert not report.ok
    assert report.to_json()["pairs"] == [
        {"a": "upper plate", "b": "fore plate", "link_a": "upper_link", "link_b": "fore_link"}
    ]


def test_ignore_pairs_skips_a_pair_in_either_order() -> None:
    model = _overlapping_arm(ignore_adjacent=False, ignore_pairs=(("fore_link", "upper_link"),))
    assert pairs_at(model, [0.0, 0.0]) == []


def _sunk(fk: FkResult, dz: float) -> FkResult:
    shift = np.eye(4)
    shift[2, 3] = dz
    return dataclasses.replace(fk, links={k: shift @ v for k, v in fk.links.items()})


@pytest.mark.parametrize("floor", [True, False])
def test_the_floor_is_checked_only_when_asked_and_never_for_the_base(floor: bool) -> None:
    base = CATALOG.load("scara")
    model = dataclasses.replace(base, collision=dataclasses.replace(base.collision, floor=floor))
    report = check(model, _sunk(forward_kinematics(model, model.home), -0.5))
    floor_hits = [p for p in report.pairs if p.b == FLOOR]
    if floor:
        assert floor_hits
        assert all(p.link_a != model.base_link and p.link_b == FLOOR for p in floor_hits)
    else:
        assert floor_hits == []


def test_report_without_pairs_is_ok() -> None:
    assert CollisionReport(()).ok


# ---------------------------------------------------------------------------
# Shapes
# ---------------------------------------------------------------------------
@pytest.mark.parametrize(
    ("shape", "inner", "outer"),
    [
        (Box(0.1, 0.2, 0.3), (0.09, 0.19, 0.29), (0.0995, 0.0, 0.0)),
        (Cyl(0.05, 0.05, 0.1), (0.0, 0.09, 0.045), (0.0, 0.0, 0.0495)),
        (Cyl(0.05, 0.05, 0.1, r_inner=0.02), (0.03, 0.0, 0.0), (0.0, 0.0, 0.0)),
        (Sphere(0.1), (0.0, 0.098, 0.0), (0.0, 0.0995, 0.0)),
        (Hull(0.06, 0.05, 0.38, 0.0125), (0.0, 0.4, 0.0), (0.0, 0.0, 0.012)),
        (Hull(0.07, 0.055, 0.3, 0.035, (Hole(0.0, 0.3, 0.02),)), (0.0, 0.15, 0.0), (0.0, 0.3, 0.0)),
    ],
)
def test_inside_is_strict_and_shrunk_by_the_tolerance(
    shape: Box | Cyl | Sphere | Hull, inner: tuple[float, ...], outer: tuple[float, ...]
) -> None:
    assert inside(shape, np.array([inner])).tolist() == [True]
    assert inside(shape, np.array([outer])).tolist() == [False]


@pytest.mark.parametrize("name", sorted(BASELINE))
def test_bounding_spheres_hold_every_sample(name: str) -> None:
    # The broad phase may only skip pairs that can't touch.
    for part in collision_parts(CATALOG.load(name)):
        d = np.linalg.norm(part.samples - part.center, axis=1)
        assert d.max() <= part.radius + 1e-9, part.name


def test_samples_are_on_the_surface() -> None:
    for shape in (
        Box(0.05, 0.1, 0.02),
        Cyl(0.04, 0.03, 0.1, 0.01),
        Sphere(0.05),
        Hull(0.06, 0.05, 0.38, 0.0125),
    ):
        pts = sample_shape(shape)
        assert len(pts) > 50
        # No sample is inside its own shape, even with no tolerance to spare.
        assert not inside(shape, pts, tol=1e-6).any()
