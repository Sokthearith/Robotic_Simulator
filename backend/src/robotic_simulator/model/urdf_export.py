"""Write a loaded robot as URDF (ADR-0018's subset, docs/ROBOT_DESCRIPTION.md §12).

``export_urdf(model)`` turns a ``RobotModel`` into a URDF string plus a list
of plain-words warnings for what URDF cannot say. The robot file stays the
source of truth: the URDF is a one-way export for ROS tools.

What is written:

- ``<robot name>``, the robot's title and description as a comment, and one
  top-level ``<material>`` (``rgba``) per model material.
- One ``<link>`` per link. Every visual shape becomes a ``<visual>``; a
  visual with ``collide: true`` (the default) also becomes a ``<collision>``,
  as the robot format means. Shapes in ``collisions`` become ``<collision>``
  only (and only with ``collide: true``, as the collision checker reads them).
- Shapes: ``box``, ``sphere`` and solid straight ``cylinder`` map one to
  one (both formats have the cylinder axis along local Z). A cone
  (``radius_top != radius_bottom``) or a hollow tube (``radius_inner``) has
  no URDF equivalent: its bounding solid cylinder is written, with a warning.
  A ``hull`` becomes its bounding box, with a warning. A ``mesh`` becomes
  ``<mesh filename scale>``, visual only (ADR-0018: meshes never collide).
- One ``<joint>`` per joint (revolute, continuous, prismatic, fixed) with
  ``<origin xyz rpy>``, ``<axis>`` and ``<limit>``. A continuous joint has no
  ``lower``/``upper``. The joint's ``hardware`` block is an XML comment
  inside the joint.
- Each end effector as a fixed joint to an empty link
  (``<end effector>_link``, made unique against the robot's own names).
- 0.2 (Phase 7): a mimic joint gets ``<mimic joint multiplier offset>``
  (ADR-0022); a ``mount`` other than the plain floor becomes an empty link
  ``world`` and a fixed joint ``world_mount`` from it to the base link
  (ADR-0024; the import reads that back as the mount). A ``capsule`` becomes
  its bounding cylinder, with a warning; a ``part`` (drawn by the viewer from
  its kind) is left out, with a warning.

Placeholders. URDF requires ``effort`` (and ``velocity``) on every
``<limit>``; the robot file has no effort limits, so ``PLACEHOLDER_EFFORT``
is written (N·m for turning joints, N for prismatic ones). It is not a real
limit, and the file's header comment says so. A revolute or prismatic joint
without ``limits.velocity`` gets ``PLACEHOLDER_VELOCITY`` and a warning.

Not exported: ``inertial``, ``ik``, ``collision``, ``display``, ``home``,
``limits.acceleration`` and material metalness/roughness (URDF has no place
for them).

Numbers are SI (metres, radians, seconds) and written with ``repr``, so they
read back as the exact same floats: the URDF's FK equals ours.

The function is pure: it reads the model and returns new values.
"""

from __future__ import annotations

import math
import re
import xml.etree.ElementTree as ET
from collections.abc import Iterable, Sequence
from dataclasses import dataclass, field
from typing import Any

from robotic_simulator.model.robot import Joint, Link, Origin, RobotModel, Shape

MOUNT_RPY = {
    "floor": (0.0, 0.0, 0.0),
    "wall": (0.0, math.pi / 2, 0.0),
    "ceiling": (math.pi, 0.0, 0.0),
}
"""The ``world_mount`` joint's rpy per mount type (ADR-0024)."""

PLACEHOLDER_EFFORT = 1000.0
"""Written as ``<limit effort>``: the robot file has no effort limits."""

PLACEHOLDER_VELOCITY = 1.0
"""Written as ``<limit velocity>`` when a revolute or prismatic joint has none."""

PLACEHOLDER_INERTIA = 1e-4
"""``ixx = iyy = izz`` (kg m²) of a link that has a mass: the robot file has no
inertia tensor, and URDF's ``<inertial>`` requires one."""


@dataclass(frozen=True)
class UrdfExport:
    """The result of ``export_urdf``."""

    text: str
    """The URDF document (UTF-8 text, with an XML declaration)."""
    warnings: list[str] = field(default_factory=list)
    """What URDF could not say exactly, one plain sentence each, naming the link or joint."""
    end_effector_links: dict[str, str] = field(default_factory=dict)
    """End-effector name -> the URDF link that is its frame."""


def export_urdf(model: RobotModel) -> UrdfExport:
    """The loaded ``model`` as a URDF document, with warnings for what was approximated."""
    warnings: list[str] = []
    robot = ET.Element("robot", {"name": _clean(model.name)})
    robot.append(ET.Comment(_header(model)))

    for name, material in model.materials.items():
        element = ET.SubElement(robot, "material", {"name": _clean(name)})
        ET.SubElement(element, "color", {"rgba": _rgba(material.color)})

    for link in model.links:
        robot.append(_link(link, warnings))

    link_names = {link.name for link in model.links}
    joint_names = {joint.name for joint in model.joints}
    mount_joint = None
    if not model.mount.is_identity:
        world = _unique("world", link_names)
        robot.append(ET.Element("link", {"name": _clean(world)}))
        mount_joint = ET.Element(
            "joint", {"name": _clean(_unique("world_mount", joint_names)), "type": "fixed"}
        )
        mount_joint.append(
            ET.Comment(_comment(f"mount: {model.mount.type}, {_num(model.mount.height)} m"))
        )
        ET.SubElement(mount_joint, "parent", {"link": _clean(world)})
        ET.SubElement(mount_joint, "child", {"link": _clean(model.base_link)})
        rpy = MOUNT_RPY[model.mount.type]
        mount_joint.append(_origin(Origin(xyz=(0.0, 0.0, model.mount.height), rpy=rpy)))
    ee_links: dict[str, str] = {}
    ee_joints: list[ET.Element] = []
    for ee in model.end_effectors:
        link_name = _unique(f"{ee.name}_link", link_names)
        joint_name = _unique(f"{ee.name}_joint", joint_names)
        ee_links[ee.name] = link_name
        robot.append(ET.Element("link", {"name": _clean(link_name)}))
        joint = ET.Element("joint", {"name": _clean(joint_name), "type": "fixed"})
        joint.append(ET.Comment(_comment(f"end effector '{ee.name}'")))
        ET.SubElement(joint, "parent", {"link": _clean(ee.parent)})
        ET.SubElement(joint, "child", {"link": _clean(link_name)})
        joint.append(_origin(ee.origin))
        ee_joints.append(joint)

    if mount_joint is not None:
        robot.append(mount_joint)
    for joint in model.joints:
        robot.append(_joint(joint, warnings, model))
    robot.extend(ee_joints)

    ET.indent(robot, space="  ")
    text = '<?xml version="1.0" encoding="utf-8"?>\n' + ET.tostring(robot, encoding="unicode")
    return UrdfExport(text=text + "\n", warnings=warnings, end_effector_links=ee_links)


# ---------------------------------------------------------------------------
# Links and shapes
# ---------------------------------------------------------------------------
def _link(link: Link, warnings: list[str]) -> ET.Element:
    element = ET.Element("link", {"name": _clean(link.name)})
    collisions: list[ET.Element] = []
    for k, shape in enumerate(link.visuals):
        geometry = _geometry(shape, link.name, _shape_label("visual", k, shape), warnings)
        if geometry is None:
            continue
        geometry_element, origin = geometry
        element.append(_part("visual", shape, origin, geometry_element, with_material=True))
        if shape.collide and shape.shape not in ("mesh", "part"):
            collisions.append(_part("collision", shape, origin, geometry_element))
    for k, shape in enumerate(link.collisions):
        if not shape.collide:
            continue  # the collision checker skips it too
        label = _shape_label("collision", k, shape)
        if shape.shape == "mesh":
            warnings.append(
                f"link '{link.name}': {label} is a mesh, which is visual only (ADR-0018);"
                " it is left out of <collision>"
            )
            continue
        geometry = _geometry(shape, link.name, label, warnings)
        if geometry is not None:
            geometry_element, origin = geometry
            collisions.append(_part("collision", shape, origin, geometry_element))
    element.extend(collisions)
    if link.mass is not None:
        inertial = ET.SubElement(element, "inertial")
        com = link.com or (0.0, 0.0, 0.0)
        ET.SubElement(inertial, "origin", {"xyz": _vec(com), "rpy": "0.0 0.0 0.0"})
        ET.SubElement(inertial, "mass", {"value": _num(link.mass)})
        i = _num(PLACEHOLDER_INERTIA)
        attrs = {"ixx": i, "ixy": "0.0", "ixz": "0.0", "iyy": i, "iyz": "0.0", "izz": i}
        ET.SubElement(inertial, "inertia", attrs)
        warnings.append(
            f"link '{link.name}': its mass and centre of mass are exported, but the robot"
            f" file has no inertia tensor, so <inertia> is a placeholder"
            f" ({PLACEHOLDER_INERTIA:g} kg m² on the diagonal)"
        )
    return element


def _part(
    tag: str, shape: Shape, origin: Origin, geometry: ET.Element, with_material: bool = False
) -> ET.Element:
    attrs = {"name": _clean(shape.name)} if shape.name else {}
    part = ET.Element(tag, attrs)
    part.append(_origin(origin))
    wrapper = ET.SubElement(part, "geometry")
    wrapper.append(_copy(geometry))
    if with_material and shape.material is not None:
        ET.SubElement(part, "material", {"name": _clean(shape.material)})
    return part


def _geometry(
    shape: Shape, link: str, label: str, warnings: list[str]
) -> tuple[ET.Element, Origin] | None:
    """The URDF geometry element and the origin to place it at, or ``None`` to skip."""
    p = shape.params
    if shape.shape == "box":
        return ET.Element("box", {"size": _vec(p["size"])}), shape.origin
    if shape.shape == "sphere":
        return ET.Element("sphere", {"radius": _num(p["radius"])}), shape.origin
    if shape.shape == "cylinder":
        top, bottom = float(p["radius_top"]), float(p["radius_bottom"])
        inner = float(p.get("radius_inner") or 0.0)
        radius = max(top, bottom)
        why = []
        if top != bottom:
            why.append(f"a cone (radius_top {top:.4g} m, radius_bottom {bottom:.4g} m)")
        if inner > 0:
            why.append(f"a hollow tube (radius_inner {inner:.4g} m)")
        if why:
            warnings.append(
                f"link '{link}': {label} is {' and '.join(why)}, which URDF has no shape for;"
                f" exported as its bounding solid cylinder (radius {radius:.4g} m)"
            )
        attrs = {"radius": _num(radius), "length": _num(p["length"])}
        return ET.Element("cylinder", attrs), shape.origin
    if shape.shape == "hull":
        r1, r2, length = float(p["r1"]), float(p["r2"]), float(p["length"])
        # Circle r1 at the origin, circle r2 at +X·length, extruded along Z
        # (centred): x spans [-r1, length + r2], y spans ±max(r1, r2).
        size = (length + r1 + r2, 2.0 * max(r1, r2), float(p["thickness"]))
        centre = ((length + r2 - r1) / 2.0, 0.0, 0.0)
        warnings.append(
            f"link '{link}': {label} is a hull, which URDF has no shape for;"
            f" exported as its bounding box ({' x '.join(f'{v:.4g}' for v in size)} m)"
        )
        return ET.Element("box", {"size": _vec(size)}), _shifted(shape.origin, centre)
    if shape.shape == "capsule":
        radius, length = float(p["radius"]), float(p["length"])
        warnings.append(
            f"link '{link}': {label} is a capsule, which URDF has no shape for;"
            f" exported as its bounding cylinder (radius {radius:.4g} m,"
            f" length {length + 2 * radius:.4g} m)"
        )
        attrs = {"radius": _num(radius), "length": _num(length + 2 * radius)}
        return ET.Element("cylinder", attrs), shape.origin
    if shape.shape == "part":
        warnings.append(
            f"link '{link}': {label} is a {p.get('kind')} part, which only this app draws;"
            " it is left out (its capsules carry the collision shape)"
        )
        return None
    if shape.shape == "mesh":
        scale = p.get("scale", 1.0)
        if isinstance(scale, int | float):
            scale = (scale, scale, scale)
        attrs = {"filename": _clean(str(p.get("uri", ""))), "scale": _vec(scale)}
        return ET.Element("mesh", attrs), shape.origin
    warnings.append(
        f"link '{link}': {label} has the shape '{shape.shape}', which the URDF export"
        " doesn't know; it is left out"
    )
    return None


def _shape_label(kind: str, index: int, shape: Shape) -> str:
    return f"{kind} '{shape.name}'" if shape.name else f"{kind} #{index + 1}"


def _shifted(origin: Origin, offset: Sequence[float]) -> Origin:
    """``origin`` moved by ``offset``, given in the origin's own (rotated) frame."""
    rotation = _rpy_matrix(origin.rpy)
    xyz = tuple(origin.xyz[i] + sum(rotation[i][k] * offset[k] for k in range(3)) for i in range(3))
    return Origin(xyz=xyz, rpy=origin.rpy)  # type: ignore[arg-type]


def _rpy_matrix(rpy: Sequence[float]) -> list[list[float]]:
    """URDF's fixed-axis roll-pitch-yaw: ``R = Rz(yaw) · Ry(pitch) · Rx(roll)``."""
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


# ---------------------------------------------------------------------------
# Joints
# ---------------------------------------------------------------------------
def _joint(joint: Joint, warnings: list[str], model: RobotModel | None = None) -> ET.Element:
    element = ET.Element("joint", {"name": _clean(joint.name), "type": joint.type})
    if joint.hardware is not None:
        hw = joint.hardware
        unit = "m" if joint.type == "prismatic" else "rad"
        element.append(
            ET.Comment(
                _comment(
                    f"hardware: device '{hw.device}', channel {hw.channel},"
                    f" gear_ratio {_num(hw.gear_ratio)}, direction {hw.direction},"
                    f" zero_offset {_num(hw.zero_offset)} {unit}"
                    " (the robot file's mapping; URDF does not use it)"
                )
            )
        )
    if joint.limits.acceleration is not None:
        unit = "m/s^2" if joint.type == "prismatic" else "rad/s^2"
        element.append(
            ET.Comment(
                _comment(
                    f"limits.acceleration {_num(joint.limits.acceleration)} {unit}"
                    " (the robot file's; URDF has no acceleration limit)"
                )
            )
        )
    ET.SubElement(element, "parent", {"link": _clean(joint.parent)})
    ET.SubElement(element, "child", {"link": _clean(joint.child)})
    element.append(_origin(joint.origin))
    if joint.type == "fixed":
        return element
    ET.SubElement(element, "axis", {"xyz": _vec(joint.axis)})
    if joint.mimic is not None:
        mimic = joint.mimic
        attrs = {
            "joint": _clean(mimic.joint),
            "multiplier": _num(mimic.multiplier),
            "offset": _num(mimic.offset),
        }
        ET.SubElement(element, "mimic", attrs)
    limits = joint.limits
    if joint.type == "continuous":
        if limits.velocity is not None:
            attrs = {"effort": _num(PLACEHOLDER_EFFORT), "velocity": _num(limits.velocity)}
            ET.SubElement(element, "limit", attrs)
        return element
    velocity = limits.velocity
    if velocity is None:
        velocity = PLACEHOLDER_VELOCITY
        warnings.append(
            f"joint '{joint.name}' has no limits.velocity, which URDF requires;"
            f" wrote the placeholder {_num(PLACEHOLDER_VELOCITY)}"
        )
    lower, upper = limits.lower, limits.upper
    if joint.mimic is not None and model is not None and lower is None and upper is None:
        # A follower without limits of its own moves over its leader's range.
        leader = model.joint(joint.mimic.joint).limits
        if leader.lower is not None and leader.upper is not None:
            ends = [
                joint.mimic.multiplier * v + joint.mimic.offset
                for v in (leader.lower, leader.upper)
            ]
            lower, upper = min(ends), max(ends)
    attrs = {
        "lower": _num(lower if lower is not None else 0.0),
        "upper": _num(upper if upper is not None else 0.0),
        "effort": _num(PLACEHOLDER_EFFORT),
        "velocity": _num(velocity),
    }
    ET.SubElement(element, "limit", attrs)
    return element


# ---------------------------------------------------------------------------
# Small helpers
# ---------------------------------------------------------------------------
def _origin(origin: Origin) -> ET.Element:
    return ET.Element("origin", {"xyz": _vec(origin.xyz), "rpy": _vec(origin.rpy)})


def _num(value: float) -> str:
    """``repr``: the shortest text that reads back as the very same float."""
    return repr(float(value))


def _vec(values: Iterable[float]) -> str:
    return " ".join(_num(v) for v in values)


def _rgba(color: str) -> str:
    r, g, b = (int(color[i : i + 2], 16) / 255.0 for i in (1, 3, 5))
    return _vec((r, g, b, 1.0))


def _unique(name: str, used: set[str]) -> str:
    candidate, n = name, 2
    while candidate in used:
        candidate, n = f"{name}_{n}", n + 1
    used.add(candidate)
    return candidate


def _copy(element: ET.Element) -> ET.Element:
    return ET.Element(element.tag, dict(element.attrib))


# Characters XML 1.0 can't hold at all, even escaped.
_NOT_XML = re.compile("[^\t\n\r\x20-\ud7ff\ue000-\ufffd\U00010000-\U0010ffff]")


def _clean(text: Any) -> str:
    """Attribute text: ElementTree escapes ``<&"``; drop what XML can't hold."""
    return _NOT_XML.sub("�", str(text))


def _comment(text: str) -> str:
    """Comment text: no ``--`` inside, no ``-`` at the end (XML forbids both)."""
    text = re.sub(r"-(?=-)", "- ", _clean(text))
    if text.endswith("-"):
        text += " "
    return f" {text} "


def _header(model: RobotModel) -> str:
    lines = [model.title]
    if model.description:
        lines.append(model.description)
    lines += [
        "",
        f"Exported by Robotic Simulator from the robot file '{model.name}'"
        " (the URDF subset of ADR-0018). The robot file is the source of truth.",
        "Units: metres, radians, seconds.",
        f'effort="{_num(PLACEHOLDER_EFFORT)}" in every <limit> is a placeholder:'
        " the robot file has no effort limits, and URDF requires one.",
        "Not exported: acceleration limits (a comment in each joint), inertia tensors"
        f" (a placeholder {_num(PLACEHOLDER_INERTIA)} kg m^2 where a link has a mass),"
        " materials' metalness and roughness, and the ik, collision, display and home"
        " blocks.",
    ]
    return _comment("\n  ".join(lines))
