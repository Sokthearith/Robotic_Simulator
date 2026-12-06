"""Workspace pre-projection (``kinematics.workspace``), Phase 1.5 Step 4."""

from __future__ import annotations

import math

import pytest

from robotic_simulator.kinematics.workspace import project_target
from robotic_simulator.model.robot import IkConfig, KeepoutCylinder

PEDESTAL = IkConfig(
    keepout_cylinders=(KeepoutCylinder(center=(0.0, 0.0), radius=0.24, z_max=0.18),),
    floor_clearance=0.02,
)


def test_no_workspace_block_leaves_the_target_alone() -> None:
    p, moved = project_target(IkConfig(), [0.0, 0.0, -1.0])
    assert p.tolist() == [0.0, 0.0, -1.0]
    assert not moved


def test_outside_every_zone_is_unchanged() -> None:
    for xyz in ([0.5, 0.0, 0.1], [0.1, 0.1, 0.5], [0.0, -0.3, 0.02]):
        p, moved = project_target(PEDESTAL, xyz)
        assert p.tolist() == xyz
        assert not moved


def test_inside_the_keepout_is_pushed_out_radially_at_the_same_height() -> None:
    p, moved = project_target(PEDESTAL, [0.06, -0.08, 0.10])
    assert moved
    assert math.hypot(p[0], p[1]) == pytest.approx(0.24, abs=1e-15)
    assert math.atan2(p[1], p[0]) == pytest.approx(math.atan2(-0.08, 0.06), abs=1e-15)
    assert p[2] == 0.10


def test_above_the_keepout_top_is_allowed() -> None:
    p, moved = project_target(PEDESTAL, [0.0, 0.05, 0.18])
    assert not moved
    assert p.tolist() == [0.0, 0.05, 0.18]


def test_a_target_on_the_cylinder_axis_goes_out_along_plus_x() -> None:
    cfg = IkConfig(keepout_cylinders=(KeepoutCylinder(center=(0.1, 0.2), radius=0.05, z_max=1.0),))
    p, moved = project_target(cfg, [0.1, 0.2, 0.5])
    assert moved
    assert p.tolist() == pytest.approx([0.15, 0.2, 0.5], abs=1e-15)


def test_below_the_floor_clearance_is_raised() -> None:
    p, moved = project_target(PEDESTAL, [0.5, 0.0, -0.3])
    assert moved
    assert p.tolist() == [0.5, 0.0, 0.02]


def test_keepout_then_floor_as_in_v4() -> None:
    p, moved = project_target(PEDESTAL, [0.0, 0.0, 0.0])
    assert moved
    assert p.tolist() == pytest.approx([0.24, 0.0, 0.02], abs=1e-15)


def test_every_cylinder_is_applied() -> None:
    cfg = IkConfig(
        keepout_cylinders=(
            KeepoutCylinder(center=(0.0, 0.0), radius=0.1, z_max=0.5),
            KeepoutCylinder(center=(0.5, 0.0), radius=0.1, z_max=0.5),
        )
    )
    p, moved = project_target(cfg, [0.45, 0.0, 0.2])
    assert moved
    assert p.tolist() == pytest.approx([0.4, 0.0, 0.2], abs=1e-15)


@pytest.mark.parametrize("bad", [[0.0, 0.0], [0.0, math.nan, 0.0], [math.inf, 0.0, 0.0]])
def test_bad_targets_are_rejected(bad: list[float]) -> None:
    with pytest.raises(ValueError, match="three finite numbers"):
        project_target(PEDESTAL, bad)
