"""What the robot builder offers (ADR-0023): data only, no geometry.

Lengths are in millimetres and angles in degrees here, as v7.4's builder
(``legacy/v7.4/.../builder-catalog.js``, ``kinematics.js``) wrote them, because
the rows below are copied from it. Everything the builder writes into a robot
file is converted to unit strings (``"150mm"``, ``"90deg"``), so no unit
guessing happens downstream.

- **templates**: v7.4's eight starting robots, each a list of D-H rows, an end
  effector, a base, a mount and the link and linear styles;
- **modules**: what can be inserted into the build list: one joint of each type,
  or a ready-made group (spherical wrist, 2-axis wrist, universal joint, linear
  lift, XY gantry);
- **tools**, **bases**, **mounts**, **link styles**, **linear styles**.

The builder names no robot type: the editor renders this catalog.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Literal

JointType = Literal["revolute", "continuous", "prismatic", "fixed"]

MAX_MOVING = 8
"""Moving joints in the arm (v7.4: the DCLabRobot library's limit). Gripper fingers don't count."""
MAX_ELEMENTS = 12
"""Arm joints, fixed ones included."""


@dataclass(frozen=True)
class Row:
    """One build-list joint: a standard D-H row (mm, degrees) and its limits."""

    label: str
    type: JointType
    theta: float
    d: float
    a: float
    alpha: float
    lower: float = -180.0
    upper: float = 180.0


@dataclass(frozen=True)
class Tool:
    type: str
    length: float
    """mm, flange to TCP."""
    grip: float = 0.5


@dataclass(frozen=True)
class Template:
    id: str
    label: str
    blurb: str
    icon: str
    rows: tuple[Row, ...]
    tool: Tool
    base: str = "pedestal"
    mount: str = "floor"
    height: float = 0.0
    """mm above the floor."""
    link_style: str = "plate"
    linear_style: str = "rail"
    robot: str | None = None
    """The built-in robot file made from this template (``robots/<robot>.yaml``), if any."""


def _r(label: str, kind: str, theta: float, d: float, a: float, alpha: float,
       lower: float = -180.0, upper: float = 180.0) -> Row:  # fmt: skip
    kinds: dict[str, JointType] = {
        "R": "revolute",
        "C": "continuous",
        "P": "prismatic",
        "F": "fixed",
    }
    if kinds[kind] == "fixed":
        lower = upper = 0.0
    return Row(label, kinds[kind], theta, d, a, alpha, lower, upper)


# v7.4 kinematics.js PRESETS, row for row (theta, d, a, alpha, min, max).
TEMPLATES: tuple[Template, ...] = (
    Template(
        "articulated6",
        "6-DOF arm",
        "Industrial 6-axis arm with a spherical wrist and a parallel gripper.",
        "bot",
        (
            _r("Base Yaw", "R", 0, 150, 0, 90, -170, 170),
            _r("Shoulder Pitch", "R", 90, 0, 250, 0, -60, 110),
            _r("Elbow Pitch", "R", 0, 0, 0, 90, -140, 30),
            _r("Forearm Roll", "R", 0, 220, 0, -90, -170, 170),
            _r("Wrist Pitch", "R", 0, 0, 0, 90, -110, 110),
            _r("Tool Roll", "R", 0, 80, 0, 0, -180, 180),
        ),
        Tool("gripper2", 120),
    ),
    Template(
        "scara",
        "SCARA",
        "Fast pick and place: two horizontal arms, a Z quill and a vacuum cup.",
        "move-horizontal",
        (
            _r("Base Yaw", "R", 0, 250, 225, 0, -135, 135),
            _r("Elbow Yaw", "R", 0, 0, 175, 180, -140, 140),
            _r("Z Stroke", "P", 0, 0, 0, 0, 0, 150),
            _r("Tool Roll", "R", 0, 60, 0, 0, -180, 180),
        ),
        Tool("vacuum", 40),
        linear_style="quill",
    ),
    Template(
        "custom",
        "Custom arm",
        "Your own chain: starts as a simple 3-axis planar arm.",
        "wrench",
        (
            _r("Joint 1", "R", 0, 200, 200, 0, -180, 180),
            _r("Joint 2", "R", 0, 0, 150, 0, -150, 150),
            _r("Joint 3", "R", 0, 0, 80, 180, -150, 150),
        ),
        Tool("gripper2", 110),
    ),
    Template(
        "cartesian",
        "Cartesian",
        "XYZ gantry built from linear rails: precise and stiff.",
        "box",
        (
            _r("Lift Z", "P", 0, 250, 0, -90, 0, 300),
            _r("Travel Y", "P", 90, 150, 0, 90, 0, 400),
            _r("Travel X", "P", 90, 150, 0, 90, 0, 400),
            _r("Tool Roll", "R", 0, 40, 0, 0, -180, 180),
        ),
        Tool("gripper2", 110),
        base="plate",
        link_style="beam",
    ),
    Template(
        "cylindrical",
        "Cylindrical",
        "Rotating column with a lift and a radial reach axis.",
        "cylinder",
        (
            _r("Base Yaw", "R", 0, 150, 0, 0, -170, 170),
            _r("Lift", "P", 90, 120, 0, 90, 0, 300),
            _r("Reach", "P", 0, 150, 0, 90, 0, 300),
            _r("Wrist Roll", "C", 0, 40, 0, 0),
        ),
        Tool("gripper2", 110),
        robot="cylindrical",
    ),
    Template(
        "polar",
        "Polar",
        "Spherical robot: yaw, pitch and a telescopic boom.",
        "orbit",
        (
            _r("Base Yaw", "R", 0, 250, 0, 90, -170, 170),
            _r("Pitch", "R", 90, 0, 0, 90, -45, 80),
            _r("Extend", "P", 0, 180, 0, 0, 0, 300),
        ),
        Tool("spindle", 150),
        linear_style="telescopic",
        robot="polar",
    ),
    Template(
        "desktop",
        "Desktop 3-axis",
        "Small 3-axis desktop arm with a pen holder.",
        "pen-tool",
        (
            _r("Base", "R", 0, 100, 0, 90, -150, 150),
            _r("Shoulder", "R", 90, 0, 150, 0, -20, 120),
            _r("Elbow", "R", -90, 0, 160, 0, -120, 60),
            _r("Tool mount", "F", 0, 0, 30, 90),
        ),
        Tool("pen", 90),
        base="plate",
        robot="desktop_3axis",
    ),
    Template(
        "pantilt",
        "Pan-tilt camera",
        "Endless pan and a tilt head carrying a camera.",
        "cctv",
        (
            _r("Pan", "C", 0, 120, 0, 90),
            _r("Tilt", "R", 90, 0, 0, 90, -60, 60),
        ),
        Tool("camera", 60),
        base="plate",
        robot="pan_tilt",
    ),
)


@dataclass(frozen=True)
class Module:
    id: str
    label: str
    blurb: str
    icon: str
    rows: tuple[Row, ...] = field(default_factory=tuple)


MODULES: tuple[Module, ...] = (
    Module("revolute", "Revolute joint", "Turns within a range", "rotate-cw",
           (_r("Rotate", "R", 0, 0, 120, 0),)),
    Module("continuous", "Continuous joint", "Turns endlessly (wheel, roll)", "refresh-cw",
           (_r("Spin", "C", 0, 60, 0, 0),)),
    Module("prismatic", "Linear axis", "Slides 0 to 150 mm", "move-vertical",
           (_r("Slide", "P", 0, 60, 0, 0, 0, 150),)),
    Module("fixed", "Fixed bracket", "A rigid offset, no motor", "link-2",
           (_r("Bracket", "F", 0, 0, 80, 0),)),
    Module("wrist3", "Spherical wrist", "3 axes meeting in one point", "globe", (
        _r("Wrist 1", "R", 0, 0, 0, 90, -170, 170),
        _r("Wrist 2", "R", 0, 0, 0, -90, -110, 110),
        _r("Wrist 3", "R", 0, 60, 0, 0, -180, 180),
    )),
    Module("wrist2", "2-axis wrist", "Pitch and roll", "git-commit-vertical", (
        _r("Wrist pitch", "R", 0, 0, 0, 90, -110, 110),
        _r("Wrist roll", "R", 90, 60, 0, 0, -180, 180),
    )),
    Module("universal", "Universal joint", "Two crossed axes", "plus", (
        _r("U-joint 1", "R", 0, 0, 0, 90, -90, 90),
        _r("U-joint 2", "R", 0, 0, 80, 0, -90, 90),
    )),
    Module("lift", "Linear lift", "Z stroke 0 to 200 mm", "arrow-up-down",
           (_r("Lift", "P", 0, 60, 0, 0, 0, 200),)),
    Module("gantry", "XY gantry", "Two crossed linear axes", "grid-3x3", (
        _r("Travel X", "P", 90, 100, 0, 90, 0, 300),
        _r("Travel Y", "P", 90, 100, 0, 90, 0, 300),
    )),
)  # fmt: skip


@dataclass(frozen=True)
class ToolType:
    id: str
    label: str
    length: float
    """Default mm, flange to TCP."""
    fingers: int = 0
    stroke: float = 0.0
    """mm, the gripper's total opening."""
    icon: str = "circle-dot"


TOOLS: tuple[ToolType, ...] = (
    ToolType("flange", "Flange only", 0, icon="circle-dot"),
    ToolType("gripper2", "Parallel gripper", 120, 2, 50, "grip-horizontal"),
    ToolType("gripper3", "3-finger gripper", 130, 3, 40, "asterisk"),
    ToolType("vacuum", "Vacuum cup", 95, icon="circle-arrow-down"),
    ToolType("magnet", "Electromagnet", 55, icon="magnet"),
    ToolType("torch", "Welding torch", 190, icon="flame"),
    ToolType("spindle", "Spindle / drill", 170, icon="drill"),
    ToolType("pen", "Pen / marker", 120, icon="pen-line"),
    ToolType("camera", "Camera", 70, icon="camera"),
)

BASES: tuple[tuple[str, str, str, str], ...] = (
    ("pedestal", "Pedestal", "A round cast pedestal", "cone"),
    ("plate", "Floor plate", "A flat plate bolted down", "square"),
    ("riser", "Riser column", "A column that lifts the robot", "tower-control"),
    ("none", "None", "No base: the first joint sits on the mount", "circle-off"),
)

MOUNTS: tuple[tuple[str, str, str, float], ...] = (
    ("floor", "Floor", "Upright on the floor", 0.0),
    ("wall", "Wall", "On a wall: the first axis points along +X", 600.0),
    ("ceiling", "Ceiling", "Hanging: the first axis points down", 900.0),
)
"""(id, label, blurb, default height in mm)."""

RISER_HEIGHT = 300.0
"""mm: a riser on the floor lifts the base this much unless told otherwise."""

LINK_STYLES: tuple[tuple[str, str], ...] = (
    ("plate", "Machined plate"),
    ("tube", "Round tube"),
    ("beam", "T-slot beam"),
)
LINEAR_STYLES: tuple[tuple[str, str], ...] = (
    ("rail", "Linear rail"),
    ("telescopic", "Telescopic"),
    ("quill", "Quill / spline"),
)

DEFAULT_SPEED: dict[JointType, tuple[str, str]] = {
    "revolute": ("90deg/s", "360deg/s^2"),
    "continuous": ("90deg/s", "360deg/s^2"),
    "prismatic": ("100mm/s", "400mm/s^2"),
}
"""Velocity and acceleration limits the builder writes for a new joint."""


def template(template_id: str) -> Template | None:
    return next((t for t in TEMPLATES if t.id == template_id), None)


def tool_type(tool_id: str) -> ToolType | None:
    return next((t for t in TOOLS if t.id == tool_id), None)


def module(module_id: str) -> Module | None:
    return next((m for m in MODULES if m.id == module_id), None)


def mount_height(mount: str) -> float:
    """The default height (mm) of a mount type."""
    return next((h for m, _l, _b, h in MOUNTS if m == mount), 0.0)


# ---------------------------------------------------------------------------
# Robot-file forms


def number(value: float) -> str:
    """A number without trailing zeros: 150.0 -> "150", 0.5 -> "0.5"."""
    text = f"{value:.6f}".rstrip("0").rstrip(".")
    return "0" if text in ("-0", "") else text


def mm(value: float) -> str:
    return f"{number(value)}mm"


def deg(value: float) -> str:
    return f"{number(value)}deg"


def joint_file(row: Row, name: str) -> dict[str, Any]:
    """One build-list row as a robot-file joint (parent and child are set when the
    chain is linked); units are explicit strings."""
    out: dict[str, Any] = {
        "name": name,
        "type": row.type,
        "parent": "",
        "child": "",
        "dh": {
            "theta": deg(row.theta),
            "d": mm(row.d),
            "a": mm(row.a),
            "alpha": deg(row.alpha),
        },
    }
    if row.type != "fixed":
        velocity, acceleration = DEFAULT_SPEED[row.type]
        limits: dict[str, Any] = {}
        if row.type == "revolute":
            limits = {"lower": deg(row.lower), "upper": deg(row.upper)}
        elif row.type == "prismatic":
            limits = {"lower": mm(row.lower), "upper": mm(row.upper)}
        out["limits"] = {**limits, "velocity": velocity, "acceleration": acceleration}
    out["display"] = {"label": row.label}
    return out


def slug(label: str) -> str:
    """A joint name from a label: "Base Yaw" -> "base_yaw"."""
    out = "".join(c if c.isalnum() else "_" for c in label.lower())
    out = "_".join(part for part in out.split("_") if part)
    if not out or not out[0].isalpha():
        out = f"joint_{out}" if out else "joint"
    return out[:48]


def unique(name: str, taken: set[str]) -> str:
    if name not in taken:
        return name
    i = 2
    while f"{name}_{i}" in taken:
        i += 1
    return f"{name}_{i}"


def catalog_json() -> dict[str, Any]:
    """``GET /api/editor/builder/catalog`` without the templates' drafts (see ``api``)."""

    def joints(rows: tuple[Row, ...]) -> list[dict[str, Any]]:
        taken: set[str] = set()
        out = []
        for row in rows:
            name = unique(slug(row.label), taken)
            taken.add(name)
            out.append(joint_file(row, name))
        return out

    return {
        "templates": [
            {
                "id": t.id,
                "label": t.label,
                "blurb": t.blurb,
                "icon": t.icon,
                "robot": t.robot,
                "dof": sum(r.type != "fixed" for r in t.rows),
                "tool": t.tool.type,
            }
            for t in TEMPLATES
        ],
        "modules": [
            {
                "id": m.id,
                "label": m.label,
                "blurb": m.blurb,
                "icon": m.icon,
                "joints": joints(m.rows),
                "moving": sum(r.type != "fixed" for r in m.rows),
            }
            for m in MODULES
        ],
        "tools": [
            {
                "id": t.id,
                "label": t.label,
                "icon": t.icon,
                "length": mm(t.length),
                "fingers": t.fingers,
                "stroke": mm(t.stroke),
            }
            for t in TOOLS
        ],
        "bases": [{"id": i, "label": label, "blurb": b, "icon": ic} for i, label, b, ic in BASES],
        "mounts": [
            {"id": i, "label": label, "blurb": b, "height": mm(h)} for i, label, b, h in MOUNTS
        ],
        "link_styles": [{"id": i, "label": label} for i, label in LINK_STYLES],
        "linear_styles": [{"id": i, "label": label} for i, label in LINEAR_STYLES],
        # Paint schemes and finishes are skipped in Phase 7 (owner): one fixed look.
        "paint_schemes": [],
        "colours": {},
        "finishes": [],
        "limits": {"moving_joints": MAX_MOVING, "parts": MAX_ELEMENTS},
    }
