"""GLB mesh visuals in the robot description (P6-T2, ADR-0018, ROBOT_DESCRIPTION.md §3).

A mesh is drawn only: it is never a collision shape, its ``uri`` is a ``.glb``
inside the robot's folder, and a link whose only shape is a mesh loads with a
warning, because collision checks and the self-test can't see it.
"""

from __future__ import annotations

import json
from typing import Any

import pytest
import yaml

from robotic_simulator.collision.checker import check, collision_parts
from robotic_simulator.kinematics.fk import forward_kinematics
from robotic_simulator.model import robot as m
from robotic_simulator.model.loader import RobotDescriptionError, load_robot_text


def robot(*, visuals: list[dict[str, Any]], collisions: list[dict[str, Any]] | None = None) -> str:
    arm: dict[str, Any] = {"name": "arm", "visuals": visuals}
    if collisions is not None:
        arm["collisions"] = collisions
    return yaml.safe_dump(
        {
            "schema": "robot-description/0.1",
            "name": "mesh_arm",
            "base_link": "base",
            "links": [
                {"name": "base", "visuals": [{"shape": "box", "size": [0.2, 0.2, 0.1]}]},
                arm,
            ],
            "joints": [
                {
                    "name": "shoulder",
                    "type": "revolute",
                    "parent": "base",
                    "child": "arm",
                    "origin": {"xyz": [0, 0, 0.2]},
                    "limits": {"lower": "-90deg", "upper": "90deg"},
                }
            ],
            "end_effectors": [{"name": "tool", "parent": "arm"}],
        },
        sort_keys=False,
    )


MESH = {"shape": "mesh", "uri": "meshes/upper_arm.glb", "scale": 0.001}
BOX = {"shape": "box", "size": ["300mm", "80mm", "80mm"], "origin": {"xyz": ["150mm", 0, 0]}}


def load(text: str) -> m.RobotModel:
    return load_robot_text(text, "robots/mesh_arm.yaml")


def problems(text: str) -> str:
    with pytest.raises(RobotDescriptionError) as info:
        load(text)
    return str(info.value)


def test_a_mesh_visual_loads_and_is_drawn_only() -> None:
    model = load(robot(visuals=[MESH], collisions=[BOX]))
    [mesh] = model.link("arm").visuals
    assert mesh.shape == "mesh" and not mesh.collide
    assert mesh.params == {"uri": "meshes/upper_arm.glb", "scale": (0.001, 0.001, 0.001)}
    assert model.warnings == ()
    served = json.loads(json.dumps(model.to_json()))["links"][1]["visuals"][0]
    assert served["params"] == {"uri": "meshes/upper_arm.glb", "scale": [0.001, 0.001, 0.001]}
    assert served["collide"] is False


def test_scale_per_axis() -> None:
    model = load(robot(visuals=[{**MESH, "scale": [1, 2, 0.5]}], collisions=[BOX]))
    assert model.link("arm").visuals[0].params["scale"] == (1.0, 2.0, 0.5)
    assert load(robot(visuals=[{"shape": "mesh", "uri": "meshes/a.glb"}], collisions=[BOX])).link(
        "arm"
    ).visuals[0].params["scale"] == (1.0, 1.0, 1.0)


def test_collisions_use_the_primitives_and_never_the_mesh() -> None:
    model = load(robot(visuals=[MESH, {**BOX, "collide": True}]))
    parts = collision_parts(model)
    assert [p.link for p in parts if p.link == "arm"] == ["arm"]  # the box only
    check(model, forward_kinematics(model, model.home))  # no "no collision geometry" error


def test_a_link_with_only_a_mesh_loads_with_a_warning() -> None:
    model = load(robot(visuals=[MESH]))
    [warning] = model.warnings
    assert "link 'arm'" in warning and "no collision shape" in warning
    assert "warnings" not in model.to_json()
    assert not [p for p in collision_parts(model) if p.link == "arm"]


def test_a_visual_primitive_that_collides_counts_as_a_collision_shape() -> None:
    assert load(robot(visuals=[MESH, BOX])).warnings == ()


def test_a_mesh_cannot_collide() -> None:
    text = problems(robot(visuals=[{**MESH, "collide": True}], collisions=[BOX]))
    assert "link 'arm', visual #1: a mesh is only drawn (collide: false)" in text, text


def test_a_mesh_is_not_a_collision_shape() -> None:
    text = problems(robot(visuals=[BOX], collisions=[MESH]))
    assert "link 'arm', collision #1" in text and "can't be a collision shape" in text, text


@pytest.mark.parametrize(
    "uri",
    [
        "../upper_arm.glb",
        "meshes/../../secret.glb",
        "/home/me/upper_arm.glb",
        "C:/meshes/upper_arm.glb",
        "https://example.com/upper_arm.glb",
        "meshes\\upper_arm.glb",
        "meshes//upper_arm.glb",
        "./upper_arm.glb",
        "meshes/upper_arm.stl",
        "meshes/upper_arm.gltf",
        "meshes/",
        "upper_arm.glb",
        "parts/upper_arm.glb",
        "meshes/.glb",
        "meshes/%2e%2e/a.glb",
        "meshes/ a.glb",
        "meshes/sub /a.glb",
        "meshes/a.glb?x=1",
    ],
)
def test_a_uri_outside_the_robots_folder_or_not_glb_is_refused(uri: str) -> None:
    text = problems(robot(visuals=[{**MESH, "uri": uri}], collisions=[BOX]))
    assert f"link 'arm', visual #1: uri {uri!r} must be a .glb file in the meshes folder" in text, (
        text
    )


@pytest.mark.parametrize("uri", ["meshes/upper_arm.glb", "meshes/arm/Upper-Arm v2.GLB"])
def test_a_relative_glb_is_accepted(uri: str) -> None:
    load(robot(visuals=[{**MESH, "uri": uri}], collisions=[BOX]))


def test_scale_is_a_number_not_true_or_false() -> None:
    text = problems(robot(visuals=[{**MESH, "scale": True}], collisions=[BOX]))
    assert "scale is a number" in text, text


@pytest.mark.parametrize("scale", [0, -1, [1, 0, 1]])
def test_scale_must_be_positive(scale: Any) -> None:
    text = problems(robot(visuals=[{**MESH, "scale": scale}], collisions=[BOX]))
    assert "link 'arm', visual #1: scale must be greater than 0" in text, text
