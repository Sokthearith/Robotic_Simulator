"""A builder draft -> a complete ``robot-description/0.2`` robot file (ADR-0023).

A **builder draft** is a robot file (as JSON) with a ``builder:`` block. Its
*arm* is the list of joints the builder didn't generate, in file order, each a
D-H row (ROBOT_DESCRIPTION.md §4a). ``generate`` rewrites everything else from
the arm, the end effector's ``tool`` (ADR-0023), the ``mount`` (ADR-0024) and
``builder.base`` / ``builder.styles``:

- the chain: arm joint *k* goes from ``link_{k-1}`` (the base link for the
  first) to ``link_k``;
- the tool: a fixed D-H joint ``tool_flange`` (a zero row, so the ``tool``
  link frame is the last D-H frame *n*), the end effector ``tcp`` at
  ``length`` along its z (v7.4's ``tcp = frame n · Tz(length)``), and for a
  gripper its fingers: prismatic joints, the first one moving and the others
  following it (``mimic``, ADR-0022);
- the shapes: simple ``part`` visuals for the base, each joint's housing,
  rail, sleeve or bracket, each link's ``d`` and ``a`` segments and the tool,
  and ``capsule`` collisions fitted to the segments, the tool and the fingers
  (ADR-0021), so a folded pose collides. Shapes the builder made are named
  ``"build …"``; a link's other shapes are kept.

Geometry is placed at the zero pose from the backend's own forward kinematics
and written in each link's frame (ADR-0001: the browser computes nothing).
Pure: a new draft comes back, the input is left alone.
"""

from __future__ import annotations

import copy
import math
from dataclasses import dataclass
from typing import Any

import numpy as np
import yaml

from robotic_simulator.kinematics.fk import forward_kinematics
from robotic_simulator.model.builder import catalog as cat
from robotic_simulator.model.dh import origin_of, tail
from robotic_simulator.model.loader import RobotDescriptionError, load_robot_text
from robotic_simulator.model.robot import RobotModel
from robotic_simulator.model.units import Kind, parse_quantity

SCHEMA = "robot-description/0.2"
PREFIX = "build "
"""Shapes the builder made are named ``"build <what>"``."""
TOOL_LINK = "tool"
TOOL_JOINT = "tool_flange"
TCP = "tcp"
MATERIALS: dict[str, dict[str, Any]] = {
    "build_housing": {"color": "#2f5f8f", "metalness": 0.35, "roughness": 0.4},
    "build_link": {"color": "#c8cdd4", "metalness": 0.6, "roughness": 0.35},
    "build_base": {"color": "#3a3f47", "metalness": 0.3, "roughness": 0.6},
    "build_tool": {"color": "#1f2227", "metalness": 0.4, "roughness": 0.45},
}
FINISHES: dict[str, str] = {
    "build_housing": "gloss",
    "build_link": "metallic",
    "build_base": "matte",
    "build_tool": "matte",
}
"""The paint finish of each generated material's parts (the viewer's look, P7-T9)."""
_EPS = 1e-6


@dataclass(frozen=True)
class Note:
    """A design note on a draft that loads: ``path`` points into it."""

    path: str
    message: str

    def to_json(self) -> dict[str, str]:
        return {"path": self.path, "message": self.message}


class BuilderError(ValueError):
    """A draft the builder can't make parts for (the message says why)."""


# ---------------------------------------------------------------------------
# Small readers


def _length(value: Any, default: float = 0.0) -> float:
    try:
        return parse_quantity(value, Kind.LENGTH)
    except (ValueError, TypeError):
        return default


def _angle(value: Any, default: float = 0.0) -> float:
    try:
        return parse_quantity(value, Kind.ANGLE)
    except (ValueError, TypeError):
        return default


def _dicts(value: Any) -> list[dict[str, Any]]:
    return [v for v in value if isinstance(v, dict)] if isinstance(value, list) else []


def generated_names(draft: dict[str, Any]) -> tuple[set[str], set[str]]:
    """The links and joints the builder generated (its ``builder.generated`` record)."""
    block = draft.get("builder")
    gen = block.get("generated") if isinstance(block, dict) else None
    if not isinstance(gen, dict):
        return set(), set()
    links = {str(n) for n in gen.get("links", []) if isinstance(n, str)}
    joints = {str(n) for n in gen.get("joints", []) if isinstance(n, str)}
    return links, joints


def arm_joints(draft: dict[str, Any]) -> list[dict[str, Any]]:
    """The build list: the joints the builder didn't generate, in file order."""
    _links, joints = generated_names(draft)
    return [j for j in _dicts(draft.get("joints")) if j.get("name") not in joints]


@dataclass(frozen=True)
class ToolSpec:
    type: str
    length: float
    """m."""
    grip: float


def read_tool(draft: dict[str, Any]) -> ToolSpec:
    ees = _dicts(draft.get("end_effectors"))
    raw = ees[0].get("tool") if ees else None
    if not isinstance(raw, dict) or cat.tool_type(str(raw.get("type"))) is None:
        return ToolSpec("flange", 0.0, 0.5)
    grip = raw.get("grip")
    grip_value = (
        float(grip) if isinstance(grip, int | float) and not isinstance(grip, bool) else 0.5
    )
    return ToolSpec(
        str(raw["type"]), max(0.0, _length(raw.get("length"))), min(1.0, max(0.0, grip_value))
    )


# ---------------------------------------------------------------------------
# Building a draft from rows (templates, the v7.4 import)


def from_rows(
    *,
    name: str,
    title: str,
    rows: list[tuple[cat.Row, str | None]],
    tool: cat.Tool,
    base: str = "pedestal",
    mount: str = "floor",
    height: float = 0.0,
    link_style: str = "plate",
    linear_style: str = "rail",
    template: str | None = None,
    description: str | None = None,
) -> dict[str, Any]:
    """A builder draft from build-list rows (mm, degrees; an optional joint name each),
    then ``generate`` d."""
    taken: set[str] = {TOOL_JOINT}
    joints = []
    for row, wanted in rows:
        joint_name = cat.unique(wanted or cat.slug(row.label), taken)
        taken.add(joint_name)
        joints.append(cat.joint_file(row, joint_name))
    draft: dict[str, Any] = {
        "schema": SCHEMA,
        "name": name,
        "title": title,
        "description": description or "Made in the robot builder.",
        "base_link": "base",
        "mount": {"type": mount, "height": cat.mm(height)},
        "links": [{"name": "base"}],
        "joints": joints,
        "end_effectors": [
            {
                "name": TCP,
                "parent": "base",
                "tool": {"type": tool.type, "length": cat.mm(tool.length), "grip": tool.grip},
            }
        ],
        "ik": {"solver": "dls", "orientation": "none"},
        "collision": {"ignore_adjacent": True},
        "builder": {
            "version": 1,
            "template": template,
            "base": base,
            "styles": {"link": link_style, "linear": linear_style},
            "parts": [],
            "paint": {},
        },
    }
    out, _warnings = generate(draft)
    return out


def template_draft(template_id: str) -> dict[str, Any]:
    """A v7.4 template as a builder draft. Raises ``KeyError`` for an unknown id."""
    t = cat.template(template_id)
    if t is None:
        raise KeyError(template_id)
    height = t.height
    if t.base == "riser" and t.mount == "floor" and height == 0:
        height = cat.RISER_HEIGHT
    return from_rows(
        name=t.robot or t.id,
        title=t.label,
        description=t.blurb,
        rows=[(row, None) for row in t.rows],
        tool=t.tool,
        base=t.base,
        mount=t.mount,
        height=height,
        link_style=t.link_style,
        linear_style=t.linear_style,
        template=t.id,
    )


# ---------------------------------------------------------------------------
# generate


def generate(draft: dict[str, Any]) -> tuple[dict[str, Any], list[Note]]:
    """The draft with its chain, tool, fingers, parts and capsules rewritten, and its
    design warnings. A draft the loader refuses comes back with the chain and tool
    rewritten but no shapes (the editor shows the loader's problems as usual).
    Raises ``BuilderError`` for a draft that isn't a builder draft of D-H rows."""
    block = draft.get("builder")
    if not isinstance(block, dict):
        raise BuilderError(
            "this robot wasn't made in the builder (it has no builder block):"
            " pick a template to start one, or edit this robot in the Robot tab"
        )
    gen_links, gen_joints = generated_names(draft)
    arm = [copy.deepcopy(j) for j in arm_joints(draft)]
    if not arm:
        raise BuilderError("the build list is empty: add at least one joint")
    for i, joint in enumerate(arm):
        if not isinstance(joint.get("dh"), dict):
            raise BuilderError(
                f"joint {i + 1} ('{joint.get('name')}') is an origin joint: the builder"
                " handles D-H rows only, so edit this robot in the Robot tab"
            )

    base = str(draft.get("base_link") or "base")
    old_links = {str(link.get("name")): link for link in _dicts(draft.get("links"))}
    taken_joints = {str(j.get("name")) for j in arm}

    # The chain: base -> link_1 -> … -> link_n -> tool
    links: list[dict[str, Any]] = [_kept(old_links.get(base), base)]
    parent = base
    for k, joint in enumerate(arm, start=1):
        child = f"link_{k}"
        joint["parent"], joint["child"] = parent, child
        links.append(_kept(old_links.get(child), child))
        parent = child
    tool = read_tool(draft)
    spec = cat.tool_type(tool.type)
    assert spec is not None
    flange = cat.unique(TOOL_JOINT, taken_joints)
    joints: list[dict[str, Any]] = [
        *arm,
        {
            "name": flange,
            "type": "fixed",
            "parent": parent,
            "child": TOOL_LINK,
            "dh": {"theta": 0, "d": 0, "a": 0, "alpha": 0},
        },
    ]
    links.append(_kept(old_links.get(TOOL_LINK), TOOL_LINK))
    new_links = [TOOL_LINK]
    new_joints = [flange]
    fingers = _fingers(tool, spec, taken_joints | {flange})
    for joint, link in fingers:
        joints.append(joint)
        links.append(_kept(old_links.get(link), link))
        new_links.append(link)
        new_joints.append(joint["name"])

    ees = _dicts(draft.get("end_effectors"))
    old_ee = copy.deepcopy(ees[0]) if ees else {}
    ee: dict[str, Any] = {
        "name": old_ee.pop("name", TCP),
        "parent": TOOL_LINK,
        "origin": {"xyz": [0, 0, cat.mm(tool.length * 1000)]},
        "tool": {"type": tool.type, "length": cat.mm(tool.length * 1000), "grip": tool.grip},
    }
    for key, value in old_ee.items():
        ee.setdefault(key, value)

    home = {k: v for k, v in (draft.get("home") or {}).items() if k in taken_joints}
    if fingers:
        home[fingers[0][0]["name"]] = cat.mm(tool.grip * spec.stroke / 2)

    builder = dict(block)
    builder["generated"] = {"links": new_links, "joints": new_joints}
    builder.setdefault("version", 1)
    builder.setdefault("styles", {})
    builder.setdefault("parts", [])
    builder.setdefault("paint", {})
    if builder.get("base") not in {b[0] for b in cat.BASES}:
        builder["base"] = "pedestal"
    builder["parts"] = _groups(builder.get("parts"), taken_joints)

    materials = {
        k: v for k, v in (draft.get("materials") or {}).items() if k != "editor_link"
    }  # the D-H table's own shapes are replaced by parts
    materials.update(copy.deepcopy(MATERIALS))
    out: dict[str, Any] = {
        "schema": SCHEMA,
        "name": draft.get("name", "my_robot"),
        "title": draft.get("title", "My robot"),
        "description": draft.get("description", "Made in the robot builder."),
        "base_link": base,
        "mount": _mount(draft.get("mount")),
        "materials": materials,
        "links": links,
        "joints": joints,
        "end_effectors": [ee, *copy.deepcopy(ees[1:])],
        "ik": draft.get("ik") or {"solver": "dls", "orientation": "none"},
        "collision": draft.get("collision") or {"ignore_adjacent": True},
    }
    for key, value in draft.items():  # anything else the file has (display, …), kept as is
        if key not in out and key not in ("home", "builder"):
            out[key] = value
    if home:
        out["home"] = home
    out["builder"] = builder

    try:
        model = load_robot_text(_yaml(out), filename="draft")
    except RobotDescriptionError:
        return out, []
    _Shapes(out, model, arm, tool, spec, [f[1] for f in fingers]).place()
    return out, design_warnings(out, model, arm, tool)


def _kept(link: dict[str, Any] | None, name: str) -> dict[str, Any]:
    """A link of that name, with only the shapes the builder (or the table) didn't make."""
    out: dict[str, Any] = {"name": name}
    if link is None:
        return out
    for key, value in link.items():
        if key == "name":
            continue
        if key in ("visuals", "collisions"):
            mine = [s for s in _dicts(value) if not _generated(s)]
            if mine:
                out[key] = copy.deepcopy(mine)
        else:
            out[key] = copy.deepcopy(value)
    return out


def _generated(shape: dict[str, Any]) -> bool:
    label = shape.get("name")
    return isinstance(label, str) and (label.startswith(PREFIX) or label.startswith("auto "))


def _groups(parts: Any, names: set[str]) -> list[dict[str, Any]]:
    """The module groups (``{kind, joints}``) whose joints are all still in the arm."""
    out = []
    for group in _dicts(parts):
        members = [n for n in group.get("joints", []) if isinstance(n, str)]
        if members and all(n in names for n in members):
            out.append(group)
    return out


def _mount(raw: Any) -> dict[str, Any]:
    if not isinstance(raw, dict) or raw.get("type") not in ("floor", "wall", "ceiling"):
        return {"type": "floor", "height": "0mm"}
    return {"type": raw["type"], "height": raw.get("height", 0)}


def _fingers(
    tool: ToolSpec, spec: cat.ToolType, taken: set[str]
) -> list[tuple[dict[str, Any], str]]:
    """A gripper's finger joints (the first moves, the others follow it) and links."""
    if spec.fingers == 0:
        return []
    half = spec.stroke / 2
    body = _tool_body_length(tool, spec)
    gap = 0.012  # m: each closed finger's distance from the tool axis
    out = []
    leader = ""
    for i in range(spec.fingers):
        angle = 0.0 if spec.fingers == 2 and i == 0 else (180.0 if spec.fingers == 2 else 120.0 * i)
        link = f"finger_{i + 1}"
        name = cat.unique(f"{link}_joint", taken)
        taken.add(name)
        rad = math.radians(angle)
        joint: dict[str, Any] = {
            "name": name,
            "type": "prismatic",
            "parent": TOOL_LINK,
            "child": link,
            "origin": {
                "xyz": [_r(gap * math.cos(rad)), _r(gap * math.sin(rad)), _r(body)],
                **({"rpy": [0, 0, cat.deg(angle)]} if angle else {}),
            },
            "axis": [1, 0, 0],
            "limits": {
                "lower": "0mm",
                "upper": cat.mm(half),
                "velocity": "50mm/s",
                "acceleration": "200mm/s^2",
            },
        }
        if i == 0:
            leader = name
        else:
            joint["mimic"] = {"joint": leader, "multiplier": 1, "offset": 0}
        out.append((joint, link))
    return out


def _tool_body_length(tool: ToolSpec, spec: cat.ToolType) -> float:
    """m: the tool body, from the flange; a gripper's fingers make up the rest."""
    if spec.fingers:
        return max(0.01, tool.length - _finger_length(tool))
    return max(0.0, tool.length)


def _finger_length(tool: ToolSpec) -> float:
    return min(0.08, max(0.02, 0.45 * tool.length))


def _r(value: float) -> float:
    out = round(float(value), 6)
    return 0.0 if out == 0 else out


def _yaml(draft: dict[str, Any]) -> str:
    return yaml.safe_dump(draft, sort_keys=False, allow_unicode=True)


# ---------------------------------------------------------------------------
# Shapes


def _frame(center: np.ndarray, z: np.ndarray, x_hint: np.ndarray) -> np.ndarray:
    """A frame at ``center`` with local z along ``z`` and x as close to ``x_hint`` as possible."""
    z = z / np.linalg.norm(z)
    x = x_hint - z * float(np.dot(x_hint, z))
    if np.linalg.norm(x) < 1e-9:
        other = np.array([1.0, 0, 0]) if abs(z[0]) < 0.9 else np.array([0, 1.0, 0])
        x = other - z * float(np.dot(other, z))
    x = x / np.linalg.norm(x)
    t = np.eye(4)
    t[:3, 0], t[:3, 1], t[:3, 2], t[:3, 3] = x, np.cross(z, x), z, center
    return t


def _origin(local: np.ndarray) -> dict[str, Any]:
    o = origin_of(local)
    out: dict[str, Any] = {}
    xyz = [_r(v) for v in o.xyz]
    if any(xyz):
        out["xyz"] = xyz
    rpy = [round(math.degrees(v), 4) for v in o.rpy]
    if any(abs(v) > 1e-9 for v in rpy):
        out["rpy"] = [cat.deg(v) if abs(v) > 1e-9 else 0 for v in rpy]
    return out


class _Shapes:
    """Places every part and capsule at the zero pose, in its link's frame."""

    def __init__(
        self,
        draft: dict[str, Any],
        model: RobotModel,
        arm: list[dict[str, Any]],
        tool: ToolSpec,
        spec: cat.ToolType,
        finger_links: list[str],
    ) -> None:
        self.draft = draft
        self.model = model
        self.arm = arm
        self.tool = tool
        self.spec = spec
        self.finger_links = finger_links
        fk = forward_kinematics(model, [0.0] * len(model.joint_order))
        self.world = fk.links
        self.links = {link["name"]: link for link in draft["links"]}
        base = draft["base_link"]
        # D-H frames {0..n}, knees (each child link's origin), joint rows
        self.frames = [self.world[base]]
        self.knees: list[np.ndarray] = []
        self.rows = []
        by_name = {j.name: j for j in model.joints}
        for joint in arm:
            j = by_name[joint["name"]]
            assert j.dh is not None
            self.rows.append(j)
            child = self.world[j.child]
            self.knees.append(child[:3, 3].copy())
            self.frames.append(child @ tail(j.dh))
        styles = draft["builder"].get("styles") or {}
        self.link_style = styles.get("link", "plate")
        self.linear_style = styles.get("linear", "rail")
        self.base_type = draft["builder"].get("base", "pedestal")
        origin0 = self.frames[0][:3, 3]
        reach = max([0.2, *(float(np.linalg.norm(f[:3, 3] - origin0)) for f in self.frames)])
        self.r0 = min(0.085, max(0.022, reach * 0.08))
        self.base_top = 0.0

    def radius(self, index: int) -> float:
        """Housing radius of arm joint ``index`` (0-based): v7.4's taper toward the tool."""
        return self.r0 * max(0.5, 1 - 0.1 * index)

    def link_name(self, index: int) -> str:
        """The link a D-H frame {index} belongs to: the base for 0, else link_index."""
        return self.draft["base_link"] if index == 0 else self.rows[index - 1].child

    # ----- writing -----
    def _local(self, link: str, world: np.ndarray) -> dict[str, Any]:
        return _origin(np.linalg.inv(self.world[link]) @ world)

    def part(
        self, link: str, what: str, kind: str, params: dict[str, Any], world: np.ndarray, mat: str
    ) -> None:
        shape: dict[str, Any] = {
            "name": f"{PREFIX}{what}",
            "shape": "part",
            "kind": kind,
            "params": {k: (_r(v) if isinstance(v, float) else v) for k, v in params.items()},
        }
        origin = self._local(link, world)
        if origin:
            shape["origin"] = origin
        shape["material"] = mat
        if mat in FINISHES:
            shape["finish"] = FINISHES[mat]
        self.links[link].setdefault("visuals", []).append(shape)

    def capsule(
        self, link: str, what: str, a: np.ndarray, b: np.ndarray, radius: float, x_hint: np.ndarray
    ) -> None:
        """A capsule whose ends (caps included) are ``a`` and ``b``; nothing if too short."""
        along = b - a
        span = float(np.linalg.norm(along))
        if span < 1e-6:
            return
        radius = min(radius, span / 2)
        shape: dict[str, Any] = {
            "name": f"{PREFIX}{what}",
            "shape": "capsule",
            "radius": _r(radius),
            "length": _r(span - 2 * radius),
        }
        origin = self._local(link, _frame((a + b) / 2, along, x_hint))
        if origin:
            shape["origin"] = origin
        self.links[link].setdefault("collisions", []).append(shape)

    def ball(self, link: str, what: str, center: np.ndarray, radius: float) -> None:
        shape: dict[str, Any] = {
            "name": f"{PREFIX}{what}",
            "shape": "capsule",
            "radius": _r(radius),
            "length": 0,
        }
        origin = self._local(link, _frame(center, np.array([0, 0, 1.0]), np.array([1.0, 0, 0])))
        if origin:
            shape["origin"] = origin
        self.links[link].setdefault("collisions", []).append(shape)

    # ----- the robot -----
    def place(self) -> None:
        self.base()
        self.joints()
        self.tool_parts()

    def base(self) -> None:
        link = self.draft["base_link"]
        b = self.frames[0]
        z, x, o = b[:3, 2], b[:3, 0], b[:3, 3]
        r0 = self.r0
        mount = self.model.mount
        kind = self.base_type
        if kind in ("pedestal", "riser"):
            h = 1.6 * r0
            frame = _frame(o + z * h / 2, z, x)
            self.part(
                link, "pedestal", "pedestal", {"radius": 1.4 * r0, "length": h}, frame, "build_base"
            )
            self._base_collision(
                link, "pedestal", frame, {"shape": "cylinder", "radius": 1.4 * r0, "length": h}
            )
            self.base_top = h
        elif kind == "plate":
            h = 0.25 * r0
            frame = _frame(o + z * h / 2, z, x)
            size = [4.2 * r0, 4.2 * r0, h]
            self.part(
                link,
                "floor plate",
                "base_plate",
                {"size": [_r(v) for v in size]},
                frame,
                "build_base",
            )
            self._base_collision(
                link, "floor plate", frame, {"shape": "box", "size": [_r(v) for v in size]}
            )
            self.base_top = h
        else:
            self.ball(link, "base", o, 0.5 * r0)
        if kind == "riser" and mount.type == "floor" and mount.height > 0.02:
            drop = mount.height
            frame = _frame(o - z * drop / 2, z, x)
            self.part(
                link, "riser", "riser", {"radius": 1.15 * r0, "length": drop}, frame, "build_base"
            )
            self._base_collision(
                link, "riser", frame, {"shape": "cylinder", "radius": 1.15 * r0, "length": drop}
            )
            foot = _frame(o - z * (drop - 0.15 * r0), z, x)
            size = [5 * r0, 5 * r0, 0.3 * r0]
            self.part(
                link,
                "riser foot",
                "base_plate",
                {"size": [_r(v) for v in size]},
                foot,
                "build_base",
            )
        if mount.type != "floor":
            side = max(0.35, 12 * r0)
            panel = _frame(o - z * 0.01, z, x)
            self.part(
                link, "mount panel", "base_plate", {"size": [side, side, 0.02]}, panel, "build_base"
            )

    def _base_collision(
        self, link: str, what: str, frame: np.ndarray, shape: dict[str, Any]
    ) -> None:
        out: dict[str, Any] = {"name": f"{PREFIX}{what}"}
        for key, value in shape.items():
            out[key] = _r(value) if isinstance(value, float) else value
        origin = self._local(link, frame)
        if origin:
            out["origin"] = origin
        self.links[link].setdefault("collisions", []).append(out)

    def joints(self) -> None:
        n = len(self.rows)
        housings: list[tuple[np.ndarray, float]] = []
        origin0 = self.frames[0][:3, 3]
        base_z = self.frames[0][:3, 2]
        for i, joint in enumerate(self.rows):
            prev, nxt = self.frames[i], self.frames[i + 1]
            o, axis, x_prev = prev[:3, 3], prev[:3, 2], prev[:3, 0]
            knee, nxt_o = self.knees[i], nxt[:3, 3]
            r = self.radius(i)
            parent, child = self.link_name(i), joint.child
            to_next = (knee if np.linalg.norm(knee - o) > _EPS else nxt_o) - o
            side = -1.0 if float(np.dot(to_next, axis)) < -1e-9 else 1.0
            out_axis = axis * side

            shift = 0.0
            if i == 0 and np.linalg.norm(o - origin0) < _EPS:
                up = float(np.dot(axis, base_z)) * side >= 0
                shift = (self.base_top + r) * (1 if up else -1)
            if housings:
                pc, pr = housings[-1]
                if np.linalg.norm(pc - o) < pr + r:
                    clearance = pr + r + 0.12 * r
                    along = float(np.dot(to_next, out_axis))
                    shift = min(clearance, along - 0.2 * r if along > 0.4 * r else clearance)
            center = o + out_axis * shift
            start = 0.0
            label = joint.label

            if joint.type == "prismatic":
                start = self.prismatic(i, joint, parent, child, o, axis, x_prev, r)
                housings.append((o, r))
            elif joint.type == "fixed":
                frame = _frame(center, out_axis, x_prev)
                size = [1.6 * r, 1.6 * r, 1.2 * r]
                self.part(
                    parent,
                    f"{label} bracket",
                    "plate",
                    {"size": [_r(v) for v in size]},
                    frame,
                    "build_housing",
                )
                housings.append((center, 0.7 * r))
                start = max(0.0, shift) + 0.6 * r
            else:
                frame = _frame(center, out_axis, x_prev)
                self.part(
                    parent, f"{label} housing", "housing",
                    {"radius": r, "length": 1.5 * r, "continuous": joint.type == "continuous"},
                    frame, "build_housing",
                )  # fmt: skip
                flange = _frame(center + out_axis * 0.85 * r, out_axis, x_prev)
                self.part(
                    child,
                    f"{label} flange",
                    "flange",
                    {"radius": 0.8 * r, "length": 0.2 * r},
                    flange,
                    "build_link",
                )
                housings.append((center, r))
                start = max(0.0, shift) + 0.95 * r

            made = self.segments(
                i, joint, child, o, axis, out_axis, x_prev, knee, nxt_o, r, start, n
            )
            if not made and joint.type != "prismatic":
                self.ball(child, f"{label} hub", knee, 0.55 * r)

    def prismatic(
        self, i: int, joint: Any, parent: str, child: str,
        o: np.ndarray, axis: np.ndarray, x_prev: np.ndarray, r: float,
    ) -> float:  # fmt: skip
        """A linear axis: a rail, telescopic barrel or quill sleeve on the parent and the
        moving part on the child. Returns where the child's d segment may start."""
        assert joint.dh is not None
        lo = joint.limits.lower or 0.0
        hi = joint.limits.upper or 0.0
        lo, hi = min(lo, hi), max(lo, hi)
        stroke = max(0.02, hi - lo)
        d = joint.dh.d
        label = joint.label
        base_z = self.frames[0][:3, 2]
        floor_clip = i == 0 and float(np.dot(axis, base_z)) > 0.99
        child_frame = self.world[child]
        style = self.linear_style
        if style == "quill":
            frame = _frame(o, axis, x_prev)
            self.part(
                parent,
                f"{label} sleeve",
                "housing",
                {"radius": r, "length": 2.4 * r},
                frame,
                "build_housing",
            )
            shaft_c = child_frame[:3, 3] - axis * (stroke / 2)
            self.part(
                child, f"{label} quill", "quill", {"radius": 0.45 * r, "length": stroke + 2.4 * r},
                _frame(shaft_c, axis, x_prev), "build_link",
            )  # fmt: skip
            top = child_frame[:3, 3] - axis * stroke
            self.capsule(
                child, f"{label} quill", top, child_frame[:3, 3] + axis * 0.2 * r, 0.45 * r, x_prev
            )
            return 1.2 * r
        if style == "telescopic":
            low = d + lo - stroke
            if floor_clip:
                low = max(low, self.base_top)
            a, b = o + axis * max(low, 0.0), o + axis * (d + lo)
            if np.linalg.norm(b - a) > 1e-4:
                self.part(
                    parent, f"{label} barrel", "telescopic",
                    {"radius": 0.7 * r, "length": float(np.linalg.norm(b - a))},
                    _frame((a + b) / 2, axis, x_prev), "build_housing",
                )  # fmt: skip
                self.capsule(parent, f"{label} barrel", a + axis * r, b, 0.7 * r, x_prev)
            tip = child_frame[:3, 3]
            back = tip - axis * stroke
            self.part(
                child, f"{label} rod", "telescopic", {"radius": 0.42 * r, "length": stroke},
                _frame((tip + back) / 2, axis, x_prev), "build_link",
            )  # fmt: skip
            reach = min(stroke, max(d + lo, 2 * r)) * 0.5
            self.capsule(child, f"{label} rod", tip - axis * reach, tip, 0.42 * r, x_prev)
            return 0.25 * r
        # a linear rail on the parent and a carriage on the child
        low, high = d + lo - 1.2 * r, d + hi + 1.2 * r
        if floor_clip:
            low = max(low, self.base_top)
        a, b = o + axis * low, o + axis * high
        self.part(
            parent, f"{label} rail", "rail",
            {"size": [_r(0.8 * r), _r(0.8 * r), _r(high - low)]},
            _frame((a + b) / 2, axis, x_prev), "build_link",
        )  # fmt: skip
        self.capsule(parent, f"{label} rail", a, b, 0.4 * r, x_prev)
        self.part(
            child, f"{label} carriage", "carriage",
            {"size": [_r(1.8 * r), _r(1.8 * r), _r(1.6 * r)]}, child_frame, "build_housing",
        )  # fmt: skip
        tip = child_frame[:3, 3]
        self.capsule(
            child, f"{label} carriage", tip - axis * 0.8 * r, tip + axis * 0.8 * r, 0.8 * r, x_prev
        )
        return 0.9 * r

    def segments(
        self, i: int, joint: Any, child: str, o: np.ndarray, axis: np.ndarray,
        out_axis: np.ndarray, x_prev: np.ndarray, knee: np.ndarray, nxt_o: np.ndarray,
        r: float, start: float, n: int,
    ) -> bool:  # fmt: skip
        """The link's ``d`` segment (along the joint axis) and ``a`` segment (across it).
        Returns whether any was made."""
        made = False
        seg_r = 0.66 * r
        label = joint.label
        if joint.type != "prismatic":
            d_len = float(np.linalg.norm(knee - o))
            if d_len > 0.4 * r:
                d_dir = (knee - o) / d_len
                begin = start if float(np.dot(d_dir, out_axis)) > 0 else 0.95 * r
                nxt = self.rows[i + 1] if i + 1 < n else None
                meets = float(np.linalg.norm(knee - nxt_o)) < _EPS
                housing = (
                    0.6 * self.radius(i + 1)
                    if nxt is not None and nxt.type != "prismatic" and meets
                    else 0.0
                )
                length = d_len - begin - housing
                if length > 0.15 * r:
                    a = o + d_dir * begin
                    b = a + d_dir * length
                    self.segment(child, f"{label} column", a, b, seg_r, x_prev, round_=True)
                    made = True
        a_len = float(np.linalg.norm(nxt_o - knee))
        if a_len > 0.4 * r:
            self.segment(
                child,
                f"{label} link",
                knee,
                nxt_o,
                seg_r,
                axis,
                round_=False,
                plate_r=max(self.radius(min(i + 1, n - 1)), 0.85 * r),
                thick=r,
            )
            made = True
        return made

    def segment(
        self, link: str, what: str, a: np.ndarray, b: np.ndarray, seg_r: float,
        hint: np.ndarray, *, round_: bool, plate_r: float = 0.0, thick: float = 0.0,
    ) -> None:  # fmt: skip
        along = b - a
        length = float(np.linalg.norm(along))
        center = (a + b) / 2
        frame = _frame(center, along, hint)
        style = self.link_style
        if style == "beam":
            side = 1.3 * seg_r
            self.part(
                link,
                what,
                "tslot_beam",
                {"size": [_r(side), _r(side), _r(length)]},
                frame,
                "build_link",
            )
        elif style == "tube" or round_:
            self.part(link, what, "tube", {"radius": seg_r, "length": length}, frame, "build_link")
        else:
            size = [thick, 2 * plate_r, length + 2 * plate_r * 0.5]
            self.part(link, what, "plate", {"size": [_r(v) for v in size]}, frame, "build_link")
        self.capsule(link, what, a, b, seg_r * 0.95, hint)

    def tool_parts(self) -> None:
        flange = self.frames[-1]
        z, x, o = flange[:3, 2], flange[:3, 0], flange[:3, 3]
        n = len(self.rows)
        rt = self.radius(max(0, n - 1)) * 0.85
        spec, tool = self.spec, self.tool
        last = self.rows[-1]
        # A last turning joint with d = a = 0 carries the tool on its own axis:
        # start after its housing.
        offset = 0.0
        if last.type in ("revolute", "continuous") and last.dh is not None:
            if abs(last.dh.d) < _EPS and abs(last.dh.a) < _EPS:
                offset = self.radius(n - 1)
        body = _tool_body_length(tool, spec)
        if spec.id == "flange" or body <= offset + 1e-4:
            disc = _frame(o + z * 0.075 * rt, z, x)
            self.part(
                TOOL_LINK,
                "flange",
                "flange",
                {"radius": rt, "length": 0.15 * rt},
                disc,
                "build_tool",
            )
        else:
            a, b = o + z * offset, o + z * body
            self.part(
                TOOL_LINK, spec.label.lower(), "tool",
                {"type": spec.id, "radius": rt, "length": body - offset},
                _frame((a + b) / 2, z, x), "build_tool",
            )  # fmt: skip
            self.capsule(TOOL_LINK, spec.label.lower(), a, b, 0.8 * rt, x)
        length = _finger_length(tool)
        for link in self.finger_links:
            f = self.world[link]
            fz, fx, fo = f[:3, 2], f[:3, 0], f[:3, 3]
            center = fo + fz * length / 2
            size = [0.25 * rt, 0.7 * rt, length]
            self.part(
                link,
                "finger",
                "plate",
                {"size": [_r(v) for v in size]},
                _frame(center, fz, fx),
                "build_tool",
            )
            self.capsule(link, "finger", fo, fo + fz * length, 0.12 * rt, fx)


# ---------------------------------------------------------------------------
# Design warnings


def design_warnings(
    draft: dict[str, Any], model: RobotModel, arm: list[dict[str, Any]], tool: ToolSpec
) -> list[Note]:
    """Things that load but deserve a look, in plain words (v7.4's ``warningsFor``)."""
    from robotic_simulator.kinematics.reach import sample_reach  # area A's module

    out: list[Note] = []
    moving = [j for j in arm if j.get("type") != "fixed"]
    if len(moving) > cat.MAX_MOVING:
        out.append(
            Note("joints", f"The arm has {len(moving)} moving joints: at most {cat.MAX_MOVING}.")
        )
    if len(arm) > cat.MAX_ELEMENTS:
        out.append(
            Note(
                "joints",
                f"The arm has {len(arm)} joints: at most {cat.MAX_ELEMENTS}, fixed ones included.",
            )
        )
    mount = model.mount
    if mount.type == "floor" and model.joint_order:
        stats = sample_reach(model, 200)
        low = stats.z_range[0]
        if low < -0.001:
            out.append(
                Note(
                    "mount",
                    f"The tool point can reach {round(-low * 1000)} mm below the floor: fine on a"
                    " table, otherwise limit a joint's range or raise the base.",
                )
            )
    first = arm[0]
    if (
        first.get("type") == "prismatic"
        and mount.type == "floor"
        and (draft.get("builder") or {}).get("base") != "none"
    ):
        row = model.joint(str(first["name"]))
        lower = row.limits.lower or 0.0
        if row.dh is not None and row.dh.d + lower < 0.04:
            out.append(
                Note(
                    "joints[0].dh.d",
                    "J1 slides down into the base: raise its d so the carriage clears the base.",
                )
            )
    last = arm[-1]
    if last.get("type") != "fixed" and tool.length < _EPS:
        row = model.joint(str(last["name"]))
        if row.dh is not None and abs(row.dh.d) < _EPS and abs(row.dh.a) < _EPS:
            tag = sum(1 for j in arm if j.get("type") != "fixed")
            out.append(
                Note(
                    f"joints[{len(arm) - 1}]",
                    f"J{tag} has no length after it: add a tool or a d or a length, so it moves"
                    " the tool point.",
                )
            )
    return out
