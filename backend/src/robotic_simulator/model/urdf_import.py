"""URDF import: a URDF string -> a robot-file dict (``robot-description/0.1``) + warnings.

The subset is ADR-0018's (docs/ROBOT_DESCRIPTION.md §12):

- ``<link>`` with ``<visual>`` and ``<collision>`` (box, cylinder, sphere, and
  ``.glb`` meshes as ``mesh`` shapes) and the mass and centre of mass of
  ``<inertial>``;
- ``<joint>`` (revolute, continuous, prismatic, fixed) with ``<origin>``,
  ``<axis>`` (normalised; URDF's default 1 0 0) and ``<limit>`` (lower,
  upper, velocity; effort is ignored);
- ``<material>`` colours.

Everything else is skipped with one plain-words warning naming the element:
other mesh files (a placeholder box stands in for them), ``<transmission>``,
``<gazebo>``, ``<ros2_control>``, xacro, ``<mimic>`` and the rest. What our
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
from dataclasses import dataclass, field
from typing import Any

from robotic_simulator.model.schema import NAME_PATTERN, SCHEMA_ID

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
    "mimic": "mimic joints are not supported yet, so this joint moves on its own",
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


class UrdfImportError(ValueError):
    """The text is not a URDF this importer can read. The message says why."""


MAX_TEXT = 5_000_000
"""The longest URDF text imported, in characters."""
MAX_ELEMENTS = 2_000
"""The most links, and the most joints, a URDF may have (real arms have tens)."""


def import_urdf(text: str) -> UrdfImport:
    """Turn a URDF string into a robot-file dict plus warnings.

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
    try:
        root = ET.fromstring(text)
    except ET.ParseError as exc:
        raise UrdfImportError(f"this is not valid XML ({exc})") from None
    if _local(root.tag) != "robot":
        raise UrdfImportError(
            f"this is not a URDF: the top element is <{_local(root.tag)}>, not <robot>"
        )
    return _Importer(root).run()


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
    def __init__(self, root: ET.Element) -> None:
        self.root = root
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
        home: dict[str, float] = {}
        for joint in joints:
            if joint["type"] == "fixed":
                continue
            limits = joint.get("limits", {})
            lo = limits.get("lower", -math.inf)
            hi = limits.get("upper", math.inf)
            home[joint["name"]] = min(max(0.0, lo), hi)

        robot: dict[str, Any] = {
            "schema": SCHEMA_ID,
            "name": _snake(robot_name, "robot"),
            "title": robot_name,
            "base_link": link_names[root_link],
        }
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
        return UrdfImport(robot=robot, warnings=self.warnings)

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
                " (box, cylinder, sphere or a .glb mesh)"
            )
            return None
        label = el.get("name")
        if label:
            shape["name"] = f"{label} ({shape['name']})" if "name" in shape else label
        origin = self.origin(el, where)
        if not _is_identity(origin):
            shape["origin"] = origin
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
        if not filename.lower().endswith(".glb"):
            self.warnings.append(
                f"{where}: mesh '{filename}' is not a .glb file, so a placeholder box stands in"
                " for it (convert it to .glb, e.g. with Blender, and use a mesh shape)"
            )
            return {
                "shape": "box",
                "size": [_PLACEHOLDER_SIZE] * 3,
                "name": f"placeholder for {filename}",
                "_placeholder": True,  # sized in link(), once its collisions are known
            }
        uri = _mesh_uri(filename)
        if uri != filename:
            self.warnings.append(
                f"{where}: mesh '{filename}' is now '{uri}': put the file in the meshes/"
                " folder next to the robot file"
            )
        shape: dict[str, Any] = {"shape": "mesh", "uri": uri}
        if geo.get("scale") is not None:
            shape["scale"] = self.floats(geo, "scale", 3, where)
            if any(k <= 0 for k in shape["scale"]):
                raise UrdfImportError(
                    f"{where}: mesh scale must be greater than 0, got '{geo.get('scale')}'"
                )
        return shape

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
        # A fixed joint's <axis> and <limit> mean nothing, so dropping them loses nothing.
        for child_el in el:
            tag = _local(child_el.tag)
            if tag in ("parent", "child", "origin", "axis", "limit"):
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
