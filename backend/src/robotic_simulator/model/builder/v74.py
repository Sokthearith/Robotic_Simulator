"""Import a v7.4 Robot Builder file (``*.dclab-robot.json``) as a builder draft.

v7.4 saved its model as JSON (``legacy/v7.4/.../views/robot-builder.js``,
*Save*): ``{kind, name, joints: [{name, type, theta, d, a, alpha, min, max,
lead, style}], tool: {type, length, open}, base: {type, mount, height},
style}``, lengths in mm and angles in degrees, joint types ``R`` (revolute),
``C`` (continuous), ``P`` (prismatic) and ``F`` (fixed). The rows are kept as
they are; what has no place in a robot file is listed, in plain words.
"""

from __future__ import annotations

import math
from typing import Any

from robotic_simulator.model.builder import catalog as cat
from robotic_simulator.model.builder.generate import from_rows

TYPES: dict[str, cat.JointType] = {
    "R": "revolute",
    "C": "continuous",
    "P": "prismatic",
    "F": "fixed",
}
LINK_STYLES = {"auto": "plate", "tube": "tube", "beam": "beam"}


class V74ImportError(ValueError):
    """A file that isn't a v7.4 builder model (the message says why)."""


def _number(value: Any) -> float | None:
    if isinstance(value, bool) or not isinstance(value, int | float):
        return None
    return float(value) if math.isfinite(value) else None


def robot_name(text: Any) -> str:
    """A robot-file name from v7.4's free-text name: "6-DOF arm" -> "robot_6_dof_arm"."""
    out = cat.slug(str(text or "")) if text else "my_robot"
    if out.startswith("joint_"):  # cat.slug's prefix for a name not starting with a letter
        out = "robot_" + out[len("joint_") :]
    return out[:64]


def import_v74(data: Any) -> tuple[dict[str, Any], list[str]]:
    """A v7.4 builder model -> (a builder draft, what didn't carry over)."""
    if not isinstance(data, dict):
        raise V74ImportError("a v7.4 builder file is a JSON object with 'joints'")
    raw = data.get("joints")
    if not isinstance(raw, list) or not raw:
        raise V74ImportError(
            "the file has no joints: is it a v7.4 builder file (.dclab-robot.json)?"
        )
    if len(raw) > cat.MAX_ELEMENTS:
        raise V74ImportError(f"the file has {len(raw)} joints: at most {cat.MAX_ELEMENTS}")
    notes: list[str] = []
    rows: list[tuple[cat.Row, str | None]] = []
    leads = False
    for i, joint in enumerate(raw, start=1):
        if not isinstance(joint, dict):
            raise V74ImportError(f"joint {i} is not an object")
        kind = TYPES.get(str(joint.get("type")))
        if kind is None:
            raise V74ImportError(
                f"joint {i} has the unknown type {joint.get('type')!r} (R, C, P or F)"
            )
        values = {}
        for key in ("theta", "d", "a", "alpha"):
            v = _number(joint.get(key, 0))
            if v is None:
                raise V74ImportError(f"joint {i}: {key} must be a number")
            values[key] = v
        lower = _number(joint.get("min"))
        upper = _number(joint.get("max"))
        if kind in ("revolute", "prismatic"):
            if lower is None or upper is None or not lower < upper:
                raise V74ImportError(f"joint {i}: min must be a number smaller than max")
        else:
            lower, upper = 0.0, 0.0
        label = str(joint.get("name") or f"Joint {i}")[:40]
        rows.append((cat.Row(label, kind, upper=upper, lower=lower, **values), None))
        if kind == "prismatic" and _number(joint.get("lead")) not in (None, 8.0):
            leads = True
        if isinstance(joint.get("style"), dict) and joint["style"]:
            notes.append(f"Joint {i} ({label}): its own colours and size aren't carried over.")
    if sum(r.type != "fixed" for r, _ in rows) > cat.MAX_MOVING:
        raise V74ImportError(f"the file has more than {cat.MAX_MOVING} moving joints")
    if leads:
        notes.append(
            "Lead-screw leads (mm per turn) aren't part of a robot file: set each linear"
            " joint's gear ratio in the Hardware tab."
        )

    tool_raw = data.get("tool") if isinstance(data.get("tool"), dict) else {}
    tool_type = str(tool_raw.get("type", "flange"))
    spec = cat.tool_type(tool_type)
    if spec is None:
        notes.append(f"The tool {tool_type!r} is unknown: a flange is used instead.")
        spec = cat.tool_type("flange")
        assert spec is not None
    length = _number(tool_raw.get("length"))
    grip = _number(tool_raw.get("open"))
    tool = cat.Tool(
        spec.id,
        max(0.0, length if length is not None else spec.length),
        min(1.0, max(0.0, grip if grip is not None else 0.5)),
    )

    base_raw = data.get("base") if isinstance(data.get("base"), dict) else {}
    base = str(base_raw.get("type", "pedestal"))
    if base not in {b[0] for b in cat.BASES}:
        notes.append(f"The base {base!r} is unknown: a pedestal is used instead.")
        base = "pedestal"
    mount = str(base_raw.get("mount", "floor"))
    if mount not in {m[0] for m in cat.MOUNTS}:
        notes.append(f"The mount {mount!r} is unknown: the floor is used instead.")
        mount = "floor"
    height = _number(base_raw.get("height"))
    if height is None:
        height = (
            cat.RISER_HEIGHT if base == "riser" and mount == "floor" else cat.mount_height(mount)
        )
    height = max(0.0, height)

    style = data.get("style") if isinstance(data.get("style"), dict) else {}
    if any(k in style for k in ("housing", "link", "finish", "tool")):
        notes.append("Paint colours and finishes aren't carried over: the builder uses one look.")
    link_style = "plate"
    linear = "quill" if data.get("kind") == "scara" else "rail"
    for joint in raw:
        own = joint.get("style") if isinstance(joint.get("style"), dict) else {}
        if own.get("link") in LINK_STYLES:
            link_style = LINK_STYLES[own["link"]]
        if own.get("linear") in ("rail", "telescopic", "quill"):
            linear = own["linear"]

    kind = data.get("kind")
    template = kind if isinstance(kind, str) and cat.template(kind) is not None else None
    title = str(data.get("name") or "Imported robot")[:80]
    draft = from_rows(
        name=robot_name(data.get("name")),
        title=title,
        description=f"Imported from a v7.4 builder file ({title}).",
        rows=rows,
        tool=tool,
        base=base,
        mount=mount,
        height=height,
        link_style=link_style,
        linear_style=linear,
        template=template,
    )
    return draft, notes
