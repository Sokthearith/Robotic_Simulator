"""URDF import: a URDF string (+ its mesh files) -> a robot-file dict + warnings.

The subset is ADR-0018's, widened in Phase 7 (ADR-0021, 0022, 0024;
docs/ROBOT_DESCRIPTION.md §12):

- ``<link>`` with ``<visual>`` and ``<collision>`` (box, cylinder, sphere, and
  meshes as ``mesh`` shapes) and the mass and centre of mass of
  ``<inertial>``;
- ``<joint>`` (revolute, continuous, prismatic, fixed) with ``<origin>``,
  ``<axis>`` (normalised; URDF's default 1 0 0), ``<limit>`` (lower,
  upper, velocity; effort is ignored) and ``<mimic>`` (a mimic joint; a
  follower of a follower is made to follow the first leader directly);
- a root link ``world`` joined to the robot by one fixed joint that stands it
  on the floor, a wall or the ceiling becomes the robot's ``mount``;
- ``<material>`` colours.

Meshes: a ``.glb`` stays a mesh. An STL (binary or ASCII) or OBJ file given in
``files`` is converted to GLB (``mesh_convert``) and returned in
``UrdfImport.meshes`` under ``meshes/<robot>/<file>.glb``, the uri the mesh
shape gets; a link with such a mesh and no ``<collision>`` gets a bounding
capsule, with a warning. A mesh file that isn't given, a DAE, or another
format gets a placeholder box and a warning naming the file. A file over
5 MB (or 50 MB in all) is refused. Mesh files are looked up in ``files`` by
name only: nothing outside the given text and files is ever read.

Everything else is skipped with one plain-words warning naming the element:
``<transmission>``, ``<gazebo>``, ``<ros2_control>``, xacro and the rest. What our
format needs and URDF lacks is filled in: ``title``, ``base_link`` (the root
link), ``end_effectors`` (one per leaf link), ``home`` (zeros, clamped into
the limits), and the ``ik`` and ``collision`` defaults.

URDF visuals become visual-only shapes (``collide: false``) and URDF
collisions become ``collisions``, so the collision check sees what the URDF
calls collision geometry. Names are made snake_case where needed (with a
warning). Numbers come out in SI (metres, radians), like a robot file
written with bare numbers.

Security: a ``<!DOCTYPE>`` or ``<!ENTITY>`` is refused before parsing, so a
URDF can't make the backend read a file or the network. The standard library
XML parser is used; nothing outside the given string is read.

Pure: no state outside a call.
"""

from __future__ import annotations

import math
import re
import xml.etree.ElementTree as ET
from collections.abc import Mapping
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from robotic_simulator.model import mesh_convert
from robotic_simulator.model.schema import NAME_PATTERN, SCHEMA_ID, SCHEMA_ID_V2

__all__ = ["UrdfImport", "UrdfImportError", "import_urdf"]

_XACRO_NS = "http://www.ros.org/wiki/xacro"
_JOINT_TYPES = ("revolute", "continuous", "prismatic", "fixed")
_PLACEHOLDER_SIZE = 0.05  # m: the box that stands in for a mesh we can't load
_SKIPPED_TOP = {
    "transmission": "transmissions (actuator wiring for ros_control) are not imported",
    "gazebo": "Gazebo settings are not imported",
    "ros2_control": "ros2_control hardware settings are not imported"
    " (set up hardware in the editor's Hardware tab)",
}
_SKIPPED_JOINT = {
    "dynamics": "damping and friction are not imported",
    "safety_controller": "the soft limits of a safety controller are not imported",
    "calibration": "calibration offsets are not imported",
}


@dataclass(frozen=True)
class UrdfImport:
    """The result of ``import_urdf``."""

    robot: dict[str, Any]
    """A robot file as a dict (the same structure as the YAML), in SI numbers."""
    warnings: list[str] = field(default_factory=list)
    """One plain-words sentence per element that didn't carry over, naming it."""
    meshes: dict[str, bytes] = field(default_factory=dict)
    """Converted (or given) GLB files by uri (``meshes/<robot>/<file>.glb``): the
    caller writes them next to the robot file."""


class UrdfImportError(ValueError):
    """The text is not a URDF this importer can read. The message says why."""


MAX_TEXT = 5_000_000
"""The longest URDF text imported, in characters."""
MAX_ELEMENTS = 2_000
"""The most links, and the most joints, a URDF may have (real arms have tens)."""
MAX_MESH_BYTES = mesh_convert.MAX_MESH_BYTES
"""The largest mesh file imported (ADR-0021)."""
MAX_IMPORT_BYTES = 50 * 1024 * 1024
"""The most mesh bytes in one import (ADR-0021)."""
_MOUNT_RPY = {
    "floor": (0.0, 0.0, 0.0),
    "wall": (0.0, math.pi / 2, 0.0),
    "ceiling": (math.pi, 0.0, 0.0),
}


def import_urdf(text: str, files: Mapping[str, bytes] | None = None) -> UrdfImport:
    """Turn a URDF string into a robot-file dict plus warnings.

    ``files`` are the mesh files uploaded with it, by file name (or relative
    path): ``<mesh filename>`` is matched against them by its last part.

    Raises ``UrdfImportError`` (a ``ValueError``) when the text is not XML, is
    not a URDF (no ``<robot>``), declares a DOCTYPE or entity, or describes
    something that isn't a tree of links (a joint naming a missing link, two
    root links, a loop).
    """
    if not isinstance(text, str):
        raise UrdfImportError("a URDF must be given as text")
    if len(text) > MAX_TEXT:
        raise UrdfImportError(
            f"this URDF is {len(text) / 1e6:.1f} million characters long; the import takes"
            f" up to {MAX_TEXT / 1e6:g} million (a robot arm is usually well under 1)"
        )
    _refuse_unsafe(text)
    files = dict(files or {})
    for name, data in files.items():
        if len(data) > MAX_MESH_BYTES:
            raise UrdfImportError(
                f"mesh file '{name}' is {len(data) / 1e6:.1f} MB; each mesh may be up to"
                f" {MAX_MESH_BYTES // (1024 * 1024)} MB (simplify it in a CAD tool)"
            )
    if sum(len(d) for d in files.values()) > MAX_IMPORT_BYTES:
        raise UrdfImportError(
            f"the mesh files add up to more than {MAX_IMPORT_BYTES // (1024 * 1024)} MB,"
            " the most one import takes"
        )
    try:
        root = ET.fromstring(text)
    except ET.ParseError as exc:
        raise UrdfImportError(f"this is not valid XML ({exc})") from None
    if _local(root.tag) != "robot":
        raise UrdfImportError(
            f"this is not a URDF: the top element is <{_local(root.tag)}>, not <robot>"
        )
    return _Importer(root, files).run()


# ---------------------------------------------------------------------------
# Security
# ---------------------------------------------------------------------------
_UNSAFE = re.compile(r"<!\s*(DOCTYPE|ENTITY)", re.IGNORECASE)


def _refuse_unsafe(text: str) -> None:
    match = _UNSAFE.search(text)
    if match:
        word = match.group(1).upper()
        raise UrdfImportError(
            f"this URDF declares a <!{word}>, which is refused: a declaration can make"
            " the reader fetch files or expand text without end, and a URDF never needs one."
            f" Remove the <!{word} …> line and import again"
        )


# ---------------------------------------------------------------------------
# Small helpers
# ---------------------------------------------------------------------------
def _local(tag: str) -> str:
    """``{ns}name`` -> ``name``; xacro elements keep their ``xacro:`` prefix."""
    if tag.startswith("{"):
        ns, _, name = tag[1:].partition("}")
        return f"xacro:{name}" if ns == _XACRO_NS else name
    return tag


def _show(el: ET.Element) -> str:
    """An element as the user wrote it, enough to find it: ``<gazebo reference='base'>``."""
    attrs = "".join(
        f" {key}='{el.get(key)}'" for key in ("name", "reference", "type") if el.get(key)
    )
    return f"<{_local(el.tag)}{attrs}>"


def _snake(text: str, fallback: str) -> str:
    """A snake_case version of ``text``: ``upperArm-2`` -> ``upper_arm_2``."""
    words = re.sub(r"([a-z0-9])([A-Z])", r"\1_\2", text)
    name = re.sub(r"[^a-z0-9]+", "_", words.lower()).strip("_")
    if not name:
        return fallback
    return name if name[0].isalpha() else f"{fallback}_{name}"


def _assign_names(originals: list[str], kind: str, warn: list[str]) -> dict[str, str]:
    """Map every original name to a unique valid name; warn for each one changed.

    Names that are valid already keep their name and are reserved first, so a
    renamed one never takes the name of a valid one.
    """
    taken = {name for name in originals if re.fullmatch(NAME_PATTERN, name)}
    result = {name: name for name in originals if name in taken}
    for name in originals:
        if name in result:
            continue
        base = _snake(name, kind)
        new, n = base, 2
        while new in taken:
            new, n = f"{base}_{n}", n + 1
        taken.add(new)
        result[name] = new
        warn.append(
            f"{kind} '{name}' is now '{new}': names here are snake_case"
            " (lower-case letters, digits and _, starting with a letter)"
        )
    return result


def _is_identity(origin: dict[str, list[float]]) -> bool:
    return not any(origin["xyz"]) and not any(origin["rpy"])


# ---------------------------------------------------------------------------
# The importer: one per call, so the module keeps no state
# ---------------------------------------------------------------------------
class _Importer:
    def __init__(self, root: ET.Element, files: dict[str, bytes] | None = None) -> None:
        self.root = root
        self.files = files or {}
        self.robot_name = "robot"
        self.meshes: dict[str, bytes] = {}  # uri -> GLB bytes
        self.converted: dict[str, tuple[str, np.ndarray]] = {}  # file key -> (uri, points)
        self.mimic_raw: dict[str, tuple[str, float, float]] = {}  # our joint -> URDF leader...
        self.v2 = False  # a 0.2 field was used
        self.warnings: list[str] = []
        self.materials: dict[str, dict[str, Any]] = {}  # our name -> {color}
        self.material_names: dict[str, str] = {}  # URDF name -> our name
        self.no_inertia: list[str] = []  # links whose inertia matrix was dropped

    # ----- numbers -----
    def floats(
        self, el: ET.Element, attr: str, n: int, where: str, default: list[float] | None = None
    ) -> list[float]:
        raw = el.get(attr)
        if raw is None:
            if default is None:
                raise UrdfImportError(f'{where}: {_show(el)} has no {attr}="…"')
            return list(default)
        parts = raw.split()
        hint = " (is this a xacro file? run xacro first)" if "$" in raw else ""
        try:
            values = [float(p) for p in parts]
        except ValueError:
            raise UrdfImportError(
                f'{where}: {_show(el)} {attr}="{raw}" is not {n} number(s){hint}'
            ) from None
        if len(values) != n or not all(math.isfinite(v) for v in values):
            raise UrdfImportError(f'{where}: {_show(el)} {attr}="{raw}" needs {n} finite numbers')
        return values

    def number(self, el: ET.Element, attr: str, where: str) -> float | None:
        if el.get(attr) is None:
            return None
        return self.floats(el, attr, 1, where)[0]

    def origin(self, parent: ET.Element, where: str) -> dict[str, list[float]]:
        el = parent.find("origin")
        if el is None:
            return {"xyz": [0.0, 0.0, 0.0], "rpy": [0.0, 0.0, 0.0]}
        return {
            "xyz": self.floats(el, "xyz", 3, where, [0.0, 0.0, 0.0]),
            "rpy": self.floats(el, "rpy", 3, where, [0.0, 0.0, 0.0]),
        }

    # ----- the whole robot -----
    def run(self) -> UrdfImport:
        root = self.root
        robot_name = (root.get("name") or "").strip()
        if not robot_name:
            self.warnings.append("<robot> has no name, so it is called 'imported_robot'")
            robot_name = "imported_robot"

        link_els = [el for el in root if _local(el.tag) == "link"]
        joint_els = [el for el in root if _local(el.tag) == "joint"]
        if not link_els:
            raise UrdfImportError("this URDF has no <link>: a robot needs at least one")
        for kind, els in (("link", link_els), ("joint", joint_els)):
            if len(els) > MAX_ELEMENTS:
                raise UrdfImportError(
                    f"this URDF has {len(els)} <{kind}> elements; the import takes up to"
                    f" {MAX_ELEMENTS} (a robot arm has tens)"
                )
        link_orig = self.unique_names(link_els, "link")
        joint_orig = self.unique_names(joint_els, "joint")

        # Top-level materials first: links may use them before they appear.
        material_els = [el for el in root if _local(el.tag) == "material"]
        self.material_names = _assign_names(
            list(dict.fromkeys(el.get("name", "") for el in material_els if el.get("name"))),
            "material",
            self.warnings,
        )
        for el in material_els:
            self.define_material(el, f"<material name='{el.get('name', '')}'>")

        link_names = _assign_names(link_orig, "link", self.warnings)
        joint_names = _assign_names(joint_orig, "joint", self.warnings)
        tree = self.tree(joint_els, link_orig)
        self.robot_name = _snake(robot_name, "robot")

        links: list[dict[str, Any]] = []
        joints: list[dict[str, Any]] = []
        for el in root:
            tag = _local(el.tag)
            if tag == "link":
                links.append(self.link(el, link_names))
            elif tag == "joint":
                joints.append(self.joint(el, link_names, joint_names))
            elif tag == "material":
                continue  # done above
            elif tag in _SKIPPED_TOP:
                self.warnings.append(f"{_show(el)} skipped: {_SKIPPED_TOP[tag]}")
            elif tag.startswith("xacro:"):
                self.warnings.append(
                    f"{_show(el)} skipped: xacro macros are not expanded here;"
                    " run xacro first to get a plain URDF"
                )
            else:
                self.warnings.append(f"{_show(el)} skipped: it is not part of the URDF subset")
        if self.no_inertia:
            names = ", ".join(f"'{n}'" for n in self.no_inertia)
            self.warnings.append(
                f"<inertia> of link(s) {names} dropped: only the mass and centre of mass"
                " are kept (this format doesn't store an inertia matrix yet)"
            )

        root_link, leaves = tree
        base_link = link_names[root_link]
        mount, base_link = self.world_mount(links, joints, base_link)
        self.mimics(joints, joint_names)
        home: dict[str, float] = {}
        for joint in joints:
            if joint["type"] == "fixed" or "mimic" in joint:
                continue
            limits = joint.get("limits", {})
            lo = limits.get("lower", -math.inf)
            hi = limits.get("upper", math.inf)
            home[joint["name"]] = min(max(0.0, lo), hi)

        robot: dict[str, Any] = {
            "schema": SCHEMA_ID_V2 if self.v2 else SCHEMA_ID,
            "name": self.robot_name,
            "title": robot_name,
            "base_link": base_link,
        }
        if mount is not None:
            robot["mount"] = mount
        if self.materials:
            robot["materials"] = self.materials
        robot["links"] = links
        robot["joints"] = joints
        robot["end_effectors"] = [
            {
                "name": link_names[leaf],
                "parent": link_names[leaf],
                "origin": {"xyz": [0.0, 0.0, 0.0], "rpy": [0.0, 0.0, 0.0]},
            }
            for leaf in leaves
        ]
        robot["ik"] = {"solver": "dls", "orientation": "none"}
        robot["collision"] = {"ignore_adjacent": True, "ignore_pairs": [], "floor": True}
        robot["home"] = home
        return UrdfImport(robot=robot, warnings=self.warnings, meshes=self.meshes)

    # ----- 0.2: mount and mimic -----
    def world_mount(
        self, links: list[dict[str, Any]], joints: list[dict[str, Any]], base: str
    ) -> tuple[dict[str, Any] | None, str]:
        """A bare root link ``world`` with one fixed joint that stands the robot on the
        floor, a wall or the ceiling -> ``(mount, new base link)`` (ADR-0024)."""
        world = next(link for link in links if link["name"] == base)
        out = [j for j in joints if j["parent"] == base]
        if base != "world" or set(world) != {"name"} or len(out) != 1 or out[0]["type"] != "fixed":
            return None, base
        joint = out[0]
        (x, y, z), rpy = joint["origin"]["xyz"], joint["origin"]["rpy"]
        kind = next(
            (
                k
                for k, want in _MOUNT_RPY.items()
                if all(_same_angle(a, b) for a, b in zip(rpy, want, strict=True))
            ),
            None,
        )
        off_axis = abs(x) > 1e-9 or abs(y) > 1e-9
        if kind is None or off_axis or z < 0 or (kind == "ceiling" and z <= 0):
            return None, base
        links.remove(world)
        joints.remove(joint)
        if kind == "floor" and z == 0:
            return None, joint["child"]
        self.v2 = True
        self.warnings.append(
            f"the fixed joint '{joint['name']}' from 'world' is now the robot's mount:"
            f" {kind}, {z:g} m above the floor"
        )
        return {"type": kind, "height": z}, joint["child"]

    def mimics(self, joints: list[dict[str, Any]], joint_names: dict[str, str]) -> None:
        """Turn each ``<mimic>`` into a ``mimic`` block on our joint (ADR-0022)."""
        by_name = {j["name"]: j for j in joints}
        for name, (leader_orig, mult, offset) in self.mimic_raw.items():
            joint = by_name[name]
            leader_name = joint_names.get(leader_orig)
            seen = {name}
            # A follower of a follower follows the first leader directly.
            while leader_name in self.mimic_raw and leader_name not in seen:
                seen.add(leader_name)
                up, m2, o2 = self.mimic_raw[leader_name]
                mult, offset = mult * m2, mult * o2 + offset
                leader_name = joint_names.get(up)
            leader = by_name.get(leader_name) if leader_name is not None else None
            where = f"joint '{name}': <mimic joint='{leader_orig}'>"
            if leader is None or leader_name in seen:
                why = "a loop of mimic joints" if leader_name in seen else "no such joint"
                self.warnings.append(f"{where} skipped ({why}), so this joint moves on its own")
                continue
            if leader["type"] == "fixed" or (joint["type"] == "prismatic") != (
                leader["type"] == "prismatic"
            ):
                self.warnings.append(
                    f"{where} skipped: a {joint['type']} joint can't follow the"
                    f" {leader['type']} joint '{leader_name}', so it moves on its own"
                )
                continue
            if len(seen) > 1:
                self.warnings.append(
                    f"joint '{name}' follows a mimic joint; it now follows '{leader_name}'"
                    f" directly (multiplier {mult:g}, offset {offset:g})"
                )
            joint["mimic"] = {"joint": leader_name, "multiplier": mult, "offset": offset}
            self.v2 = True
            limits = joint.get("limits", {})
            lo, hi = limits.get("lower"), limits.get("upper")
            a = leader.get("limits", {}).get("lower")
            b = leader.get("limits", {}).get("upper")
            if lo is None or hi is None:
                continue
            ends = (
                (mult * a + offset, mult * b + offset) if a is not None and b is not None else None
            )
            if ends is None or min(ends) < lo - 1e-9 or max(ends) > hi + 1e-9:
                del limits["lower"], limits["upper"]
                if not limits:
                    del joint["limits"]
                self.warnings.append(
                    f"joint '{name}': its <limit> lower and upper don't hold over the whole"
                    f" range of '{leader_name}', which it follows, so they are dropped"
                    " (its range comes from the leader's)"
                )

    def unique_names(self, els: list[ET.Element], kind: str) -> list[str]:
        names: list[str] = []
        seen: set[str] = set()
        for k, el in enumerate(els):
            name = (el.get("name") or "").strip()
            if not name:
                raise UrdfImportError(f'<{kind}> #{k + 1} has no name="…"')
            if name in seen:
                raise UrdfImportError(f"two <{kind}> elements are called '{name}'")
            seen.add(name)
            names.append(name)
        return names

    # ----- the tree -----
    def tree(self, joint_els: list[ET.Element], link_orig: list[str]) -> tuple[str, list[str]]:
        """Check the links form one tree; return its root and its leaves (URDF names)."""
        parent_joint: dict[str, str] = {}
        children: dict[str, list[str]] = {}
        links = set(link_orig)
        for el in joint_els:
            name = el.get("name", "")
            ends = {}
            for end in ("parent", "child"):
                end_el = el.find(end)
                link = end_el.get("link") if end_el is not None else None
                if not link:
                    raise UrdfImportError(f"joint '{name}' has no <{end} link=\"…\"/>")
                if link not in links:
                    raise UrdfImportError(
                        f"joint '{name}': {end} link '{link}' is not a <link> in this URDF"
                    )
                ends[end] = link
            parent, child = ends["parent"], ends["child"]
            if parent == child:
                raise UrdfImportError(
                    f"joint '{name}' connects link '{child}' to itself, which makes a loop"
                )
            if child in parent_joint:
                raise UrdfImportError(
                    f"link '{child}' is the child of two joints, '{parent_joint[child]}' and"
                    f" '{name}': in a URDF every link has one parent joint"
                )
            parent_joint[child] = name
            children.setdefault(parent, []).append(child)
        roots = [link for link in link_orig if link not in parent_joint]
        if not roots:
            raise UrdfImportError(
                "every link is the child of a joint, so the joints form a loop:"
                " a URDF needs one root link that no joint moves"
            )
        if len(roots) > 1:
            names = ", ".join(f"'{r}'" for r in roots)
            raise UrdfImportError(
                f"links {names} are each the child of no joint: a URDF has exactly one root"
                " link, so connect the others to it with joints"
            )
        reached = {roots[0]}
        todo = [roots[0]]
        while todo:
            for child in children.get(todo.pop(), []):
                reached.add(child)
                todo.append(child)
        loose = [link for link in link_orig if link not in reached]
        if loose:
            names = ", ".join(f"'{n}'" for n in loose)
            raise UrdfImportError(
                f"link(s) {names} can't be reached from the root link '{roots[0]}':"
                " their joints form a loop"
            )
        leaves = [link for link in link_orig if link not in children]
        return roots[0], leaves

    # ----- materials -----
    def define_material(self, el: ET.Element, where: str) -> str | None:
        """Add a ``<material>`` with a ``<color>``; return our name, or None if unusable."""
        orig = el.get("name", "")
        color_el = el.find("color")
        if el.find("texture") is not None:
            self.warnings.append(f"{where}: its <texture> is not imported (colours only)")
        if color_el is None:
            return None
        rgba = self.floats(color_el, "rgba", 4, where, [0.5, 0.5, 0.5, 1.0])
        if rgba[3] < 1.0:
            self.warnings.append(
                f"{where}: its transparency (alpha {rgba[3]:g}) is not imported;"
                " the colour is drawn opaque"
            )
        hex_color = "#" + "".join(f"{round(min(max(c, 0.0), 1.0) * 255):02x}" for c in rgba[:3])
        name = self.material_names.get(orig) if orig else None
        if name is None:  # a visual's own colour with a name not defined at the top
            base = _snake(orig, "material") if orig else "material"
            name, n = base, 2
            while name in self.materials or name in self.material_names.values():
                name, n = f"{base}_{n}", n + 1
            if orig:
                self.material_names[orig] = name
        if name not in self.materials:
            self.materials[name] = {"color": hex_color}
        return name

    def visual_material(self, visual: ET.Element, where: str) -> str | None:
        el = visual.find("material")
        if el is None:
            return None
        orig = el.get("name", "")
        name = self.material_names.get(orig) if orig else None
        if name is not None and name in self.materials:
            return name
        defined = self.define_material(el, f"{where}, <material name='{orig}'>")
        if defined is None:
            self.warnings.append(
                f"{where}: <material name='{orig}'> has no colour here or at the top"
                " of the URDF, so the default colour is used"
            )
        return defined

    # ----- links and shapes -----
    def link(self, el: ET.Element, link_names: dict[str, str]) -> dict[str, Any]:
        orig = el.get("name", "")
        link: dict[str, Any] = {"name": link_names[orig]}
        visuals: list[dict[str, Any]] = []
        collisions: list[dict[str, Any]] = []
        placeholders: list[dict[str, Any]] = []
        counts = {"visual": 0, "collision": 0}
        for child in el:
            tag = _local(child.tag)
            if tag in counts:
                counts[tag] += 1
                label = child.get("name")
                where = f"link '{orig}', {tag} " + (f"'{label}'" if label else f"#{counts[tag]}")
                shape = self.shape(child, tag, where)
                if shape is None:
                    continue
                if tag == "visual":
                    shape["collide"] = False
                    material = self.visual_material(child, where)
                    if material is not None:
                        shape["material"] = material
                    visuals.append(shape)
                    if shape.get("_placeholder"):
                        placeholders.append(shape)
                else:
                    collisions.append(shape)
            elif tag == "inertial":
                inertial = self.inertial(child, orig)
                if inertial is not None:
                    link["inertial"] = inertial
            else:
                self.warnings.append(
                    f"link '{orig}': {_show(child)} skipped: it is not part of the URDF subset"
                )
        # A mesh we can't load: the link's first collision box stands in for it if
        # there is one, otherwise a small cube at the mesh's origin.
        box = next((c for c in collisions if c["shape"] == "box"), None)
        for shape in placeholders:
            del shape["_placeholder"]
            if box is not None:
                shape["size"] = list(box["size"])
                shape.pop("origin", None)
                if "origin" in box:
                    shape["origin"] = {k: list(v) for k, v in box["origin"].items()}
        fitted = [shape.pop("_points") for shape in visuals if "_points" in shape]
        if fitted and not collisions:
            capsule = mesh_convert.bounding_capsule(np.concatenate(fitted))
            collisions.append(
                {
                    "shape": "capsule",
                    "name": "bounding capsule",
                    "radius": capsule.radius,
                    "length": capsule.length,
                    "origin": {"xyz": list(capsule.xyz), "rpy": list(capsule.rpy)},
                }
            )
            self.v2 = True
            self.warnings.append(
                f"link '{orig}' has a mesh but no <collision>: a capsule around the mesh"
                f" (radius {capsule.radius * 1000:.0f} mm, length {capsule.length * 1000:.0f} mm)"
                " stands in for it in collision checks"
            )
        if visuals:
            link["visuals"] = visuals
        if collisions:
            link["collisions"] = collisions
        return link

    def shape(self, el: ET.Element, tag: str, where: str) -> dict[str, Any] | None:
        geometry = el.find("geometry")
        kinds = list(geometry) if geometry is not None else []
        if not kinds:
            self.warnings.append(f"{where} skipped: it has no <geometry>")
            return None
        geo = kinds[0]
        kind = _local(geo.tag)
        shape: dict[str, Any]
        if kind == "box":
            size = self.floats(geo, "size", 3, where)
            if min(size) <= 0:
                self.warnings.append(f"{where} skipped: its <box> has a size of 0 or less")
                return None
            shape = {"shape": "box", "size": size}
        elif kind == "cylinder":
            radius = self.floats(geo, "radius", 1, where)[0]
            length = self.floats(geo, "length", 1, where)[0]
            if radius <= 0 or length <= 0:
                self.warnings.append(
                    f"{where} skipped: its <cylinder> has a radius or length of 0 or less"
                )
                return None
            shape = {"shape": "cylinder", "radius": radius, "length": length}
        elif kind == "sphere":
            radius = self.floats(geo, "radius", 1, where)[0]
            if radius <= 0:
                self.warnings.append(f"{where} skipped: its <sphere> has a radius of 0 or less")
                return None
            shape = {"shape": "sphere", "radius": radius}
        elif kind == "mesh":
            mesh = self.mesh(geo, tag, where)
            if mesh is None:
                return None
            shape = mesh
        else:
            self.warnings.append(
                f"{where} skipped: <{kind}> is not a shape this format has"
                " (box, cylinder, sphere or a mesh)"
            )
            return None
        label = el.get("name")
        if label:
            shape["name"] = f"{label} ({shape['name']})" if "name" in shape else label
        origin = self.origin(el, where)
        if not _is_identity(origin):
            shape["origin"] = origin
        if "_points" in shape:  # the mesh's points in the link frame, for a capsule
            scale = np.asarray(shape.get("scale", [1.0, 1.0, 1.0]))
            shape["_points"] = _place(shape["_points"] * scale, origin)
        return shape

    def mesh(self, geo: ET.Element, tag: str, where: str) -> dict[str, Any] | None:
        filename = (geo.get("filename") or "").strip()
        if not filename:
            self.warnings.append(f"{where} skipped: its <mesh> has no filename")
            return None
        if tag == "collision":
            self.warnings.append(
                f"{where}: mesh '{filename}' dropped: meshes are visual only here,"
                " so give the link a box or cylinder for collision checks"
            )
            return None
        lower = filename.lower()
        key = self.file_for(filename)
        points = None
        if lower.endswith((".stl", ".obj")) and key is not None:
            uri, points = self.convert(key, where)
        elif lower.endswith(".glb") and key is not None:
            data = self.files[key]
            if data[:4] != b"glTF":
                raise UrdfImportError(f"{where}: mesh file '{key}' is not a GLB file")
            uri = self.mesh_slot(key)
            self.meshes[uri] = data
        elif not lower.endswith(".glb"):
            if lower.endswith(".dae"):
                why = (
                    "DAE (Collada) meshes are not supported: convert it to STL, OBJ or GLB"
                    " (e.g. with Blender) and import again"
                )
            elif lower.endswith((".stl", ".obj")):
                why = "the file wasn't uploaded with the URDF: import again with the mesh files"
            else:
                why = "meshes are STL, OBJ or GLB files"
            self.warnings.append(
                f"{where}: mesh '{filename}' can't be drawn, so a placeholder box stands in"
                f" for it ({why})"
            )
            return {
                "shape": "box",
                "size": [_PLACEHOLDER_SIZE] * 3,
                "name": f"placeholder for {filename}",
                "_placeholder": True,  # sized in link(), once its collisions are known
            }
        else:
            uri = _mesh_uri(filename)
            if uri != filename:
                self.warnings.append(
                    f"{where}: mesh '{filename}' is now '{uri}': put the file in the meshes/"
                    " folder next to the robot file"
                )
        shape: dict[str, Any] = {"shape": "mesh", "uri": uri}
        if points is not None:
            shape["_points"] = points
        if geo.get("scale") is not None:
            shape["scale"] = self.floats(geo, "scale", 3, where)
            if any(k <= 0 for k in shape["scale"]):
                raise UrdfImportError(
                    f"{where}: mesh scale must be greater than 0, got '{geo.get('scale')}'"
                )
        return shape

    def file_for(self, filename: str) -> str | None:
        """The uploaded file a ``<mesh filename>`` names: the same last part of the path
        (case ignored if needed); with several, the one sharing the longest path end."""
        want = re.split(r"[\\/]", filename)[-1]
        found = [k for k in self.files if re.split(r"[\\/]", k)[-1] == want] or [
            k for k in self.files if re.split(r"[\\/]", k)[-1].lower() == want.lower()
        ]
        if not found:
            return None
        return max(found, key=lambda k: (filename.endswith(k), len(k)))

    def mesh_slot(self, key: str) -> str:
        """A new uri ``meshes/<robot>/<stem>.glb`` for the uploaded file ``key``."""
        base = f"meshes/{self.robot_name}/{mesh_convert.stem(key)}"
        uri, n = f"{base}.glb", 2
        while uri in self.meshes:
            uri, n = f"{base}_{n}.glb", n + 1
        return uri

    def convert(self, key: str, where: str) -> tuple[str, np.ndarray]:
        """Convert an uploaded STL or OBJ to GLB once; return its uri and points."""
        if key not in self.converted:
            try:
                glb, points = mesh_convert.convert_to_glb(key, self.files[key])
            except mesh_convert.MeshError as exc:
                raise UrdfImportError(f"{where}: {exc}") from None
            uri = self.mesh_slot(key)
            self.meshes[uri] = glb
            self.converted[key] = (uri, points)
        return self.converted[key]

    def inertial(self, el: ET.Element, link: str) -> dict[str, Any] | None:
        where = f"link '{link}', <inertial>"
        mass_el = el.find("mass")
        mass = self.number(mass_el, "value", where) if mass_el is not None else None
        if el.find("inertia") is not None:
            self.no_inertia.append(link)
        if mass is None or mass <= 0:
            self.warnings.append(f"{where} skipped: it needs a <mass value> greater than 0")
            return None
        return {"mass": mass, "com": self.origin(el, where)["xyz"]}

    # ----- joints -----
    def joint(
        self, el: ET.Element, link_names: dict[str, str], joint_names: dict[str, str]
    ) -> dict[str, Any]:
        orig = el.get("name", "")
        where = f"joint '{orig}'"
        jtype = el.get("type", "")
        if jtype in ("floating", "planar"):
            self.warnings.append(
                f"{where} is {jtype}, which this format doesn't have: it is imported as fixed"
            )
            jtype = "fixed"
        elif jtype not in _JOINT_TYPES:
            raise UrdfImportError(
                f"{where}: type '{jtype}' is not a joint type"
                " (revolute, continuous, prismatic, fixed, floating or planar)"
            )
        parent = el.find("parent")
        child = el.find("child")
        assert parent is not None and child is not None  # checked by tree()
        joint: dict[str, Any] = {
            "name": joint_names[orig],
            "type": jtype,
            "parent": link_names[parent.get("link", "")],
            "child": link_names[child.get("link", "")],
            "origin": self.origin(el, where),
        }
        axis_el = el.find("axis")
        if jtype != "fixed":
            axis = [1.0, 0.0, 0.0]  # URDF's default
            if axis_el is not None:
                axis = self.floats(axis_el, "xyz", 3, where, axis)
            norm = math.sqrt(sum(a * a for a in axis))
            if norm < 1e-12:
                raise UrdfImportError(f'{where}: <axis xyz="0 0 0"> has no direction')
            joint["axis"] = [a / norm for a in axis]
            limits = self.limits(el, jtype, where)
            if limits:
                joint["limits"] = limits
        mimic_el = el.find("mimic")
        if mimic_el is not None and jtype != "fixed":
            leader = (mimic_el.get("joint") or "").strip()
            if not leader:
                self.warnings.append(f'{where}: <mimic> has no joint="…", so it is skipped')
            else:
                mult = self.number(mimic_el, "multiplier", where)
                offset = self.number(mimic_el, "offset", where)
                self.mimic_raw[joint["name"]] = (
                    leader,
                    1.0 if mult is None else mult,
                    0.0 if offset is None else offset,
                )
        # A fixed joint's <axis> and <limit> mean nothing, so dropping them loses nothing.
        for child_el in el:
            tag = _local(child_el.tag)
            if tag in ("parent", "child", "origin", "axis", "limit") or (
                tag == "mimic" and jtype != "fixed"
            ):
                continue
            reason = _SKIPPED_JOINT.get(tag, "it is not part of the URDF subset")
            self.warnings.append(f"{where}: {_show(child_el)} skipped: {reason}")
        return joint

    def limits(self, el: ET.Element, jtype: str, where: str) -> dict[str, float]:
        limit = el.find("limit")
        if limit is None:
            if jtype == "continuous":
                return {}
            raise UrdfImportError(
                f'{where} is {jtype} but has no <limit lower="…" upper="…"/>'
                " (URDF requires one for this joint type)"
            )
        result: dict[str, float] = {}
        lower = self.number(limit, "lower", where)
        upper = self.number(limit, "upper", where)
        if jtype == "continuous":
            if lower is not None or upper is not None:
                self.warnings.append(
                    f"{where}: <limit> lower and upper ignored: a continuous joint turns"
                    " without end (make it revolute to keep them)"
                )
        else:
            if lower is None or upper is None:
                self.warnings.append(
                    f"{where}: <limit> has no lower or upper, so URDF's default 0 is used"
                    + (" and the joint can't move" if lower is None and upper is None else "")
                )
            lower = 0.0 if lower is None else lower
            upper = 0.0 if upper is None else upper
            if lower > upper:
                raise UrdfImportError(
                    f'{where}: <limit lower="{lower:g}"> is above upper="{upper:g}"'
                )
            result["lower"] = lower
            result["upper"] = upper
        velocity = self.number(limit, "velocity", where)
        if velocity is not None:
            if velocity > 0:
                result["velocity"] = velocity
            else:
                self.warnings.append(
                    f'{where}: <limit velocity="{velocity:g}"> ignored: a speed limit must be'
                    " greater than 0"
                )
        return result


def _same_angle(a: float, b: float) -> bool:
    return abs(math.remainder(a - b, 2 * math.pi)) < 1e-6


def _place(points: np.ndarray, origin: dict[str, list[float]]) -> np.ndarray:
    """Points in a shape frame -> its link frame (URDF xyz, rpy)."""
    roll, pitch, yaw = origin["rpy"]
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rotation = np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )
    return points @ rotation.T + np.asarray(origin["xyz"])


def _mesh_uri(filename: str) -> str:
    """A mesh path as this format wants it: relative, under ``meshes/``, no ``..``.

    ``package://arm/meshes/visual/link1.glb`` -> ``meshes/visual/link1.glb``;
    ``file:///home/me/link1.glb`` -> ``meshes/link1.glb``.
    """
    path = re.sub(r"^[A-Za-z][A-Za-z0-9+.-]*://", "", filename).replace("\\", "/")
    parts = [p for p in path.split("/") if p not in ("", ".")]
    rest = parts[-1:]
    if "meshes" in parts[:-1]:
        last = len(parts) - 1 - parts[::-1].index("meshes")
        if ".." not in parts[last + 1 :]:
            rest = parts[last + 1 :]
    return "meshes/" + "/".join(rest)
