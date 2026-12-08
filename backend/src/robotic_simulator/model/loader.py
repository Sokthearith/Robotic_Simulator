"""Load a robot file: YAML -> schema check -> SI units -> checked ``RobotModel``.

Every problem is reported with the file, the YAML line and, where it helps,
a "did you mean" hint (docs/ROBOT_DESCRIPTION.md §11). All problems in a file
are collected and reported together, so a beginner can fix them in one pass.
"""

from __future__ import annotations

import difflib
import math
import re
import types
import typing
from collections.abc import Iterable, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from pydantic import BaseModel, ValidationError

from robotic_simulator.model import dh
from robotic_simulator.model import robot as m
from robotic_simulator.model import schema as s
from robotic_simulator.model.units import Kind, parse_quantity
from robotic_simulator.model.yaml_source import Path as DataPath
from robotic_simulator.model.yaml_source import YamlDocument, YamlSyntaxError, parse_yaml


@dataclass(frozen=True)
class Problem:
    file: str
    line: int
    message: str

    def __str__(self) -> str:
        return f"{self.file}:{self.line}: {self.message}"


class RobotDescriptionError(Exception):
    """A robot file could not be loaded. ``problems`` lists every issue found."""

    def __init__(self, problems: Sequence[Problem]) -> None:
        self.problems = list(problems)
        super().__init__("\n".join(str(p) for p in self.problems))


def did_you_mean(word: object, candidates: Iterable[str]) -> str:
    if not isinstance(word, str):
        return ""
    match = difflib.get_close_matches(word, list(candidates), n=1, cutoff=0.6)
    return f" (did you mean '{match[0]}'?)" if match else ""


def load_robot(path: str | Path) -> m.RobotModel:
    path = Path(path)
    try:
        text = path.read_text(encoding="utf-8")
    except UnicodeDecodeError as exc:
        raise RobotDescriptionError([Problem(str(path), 1, f"not UTF-8 text: {exc}")]) from exc
    return load_robot_text(text, filename=str(path), expected_name=path.stem)


def load_robot_text(
    text: str, filename: str = "<robot>", expected_name: str | None = None
) -> m.RobotModel:
    try:
        doc = parse_yaml(text)
    except YamlSyntaxError as exc:
        raise RobotDescriptionError([Problem(filename, exc.line, exc.message)]) from exc
    if not isinstance(doc.data, dict):
        raise RobotDescriptionError(
            [Problem(filename, 1, "a robot file must be a YAML mapping (schema:, name:, ...)")]
        )
    try:
        parsed = s.RobotFile.model_validate(doc.data)
    except ValidationError as exc:
        raise RobotDescriptionError(_schema_problems(exc, doc, filename)) from exc
    builder = _Builder(parsed, doc, filename)
    model = builder.build(expected_name)
    if builder.problems:
        raise RobotDescriptionError(sorted(builder.problems, key=lambda p: p.line))
    return model


# --------------------------------------------------------------------------
# Locating problems in the file
# --------------------------------------------------------------------------
_PLURAL = {"links": "link", "joints": "joint", "end_effectors": "end effector"}


def _locate(path: DataPath, data: Any, message: str) -> str:
    """Prefix ``message`` with where it happened, e.g. ``joint 'q3': limits.lower: ...``.

    The field part is left out when the message already names that field.
    """
    where = _describe(path, data, with_field=not (path and _names(message, str(path[-1]))))
    return f"{where}: {message}" if where else message


def _names(message: str, key: str) -> bool:
    """Whether ``message`` names the field ``key`` (a whole word; never a one-letter
    key like D-H's ``d`` or ``a``, which reads as part of other words)."""
    return len(key) > 1 and re.search(rf"(?<!\w){re.escape(key)}(?!\w)", message) is not None


def _describe(path: DataPath, data: Any, with_field: bool = True) -> str:
    """``("joints", 2, "limits", "lower")`` -> ``"joint 'q3': limits.lower"``."""
    prefix: list[str] = []
    rest = list(path)
    if len(rest) >= 2 and rest[0] in _PLURAL and isinstance(rest[1], int):
        kind, index = rest[0], rest[1]
        item = _get(data, (kind, index))
        name = item.get("name") if isinstance(item, dict) else None
        prefix.append(f"{_PLURAL[kind]} '{name}'" if name else f"{_PLURAL[kind]} #{index + 1}")
        rest = rest[2:]
        if len(rest) >= 2 and rest[0] in ("visuals", "collisions") and isinstance(rest[1], int):
            shape = _get(data, (kind, index, rest[0], rest[1]))
            label = shape.get("name") if isinstance(shape, dict) else None
            prefix.append(f"{rest[0][:-1]} #{rest[1] + 1}" + (f" '{label}'" if label else ""))
            rest = rest[2:]
    field = ""
    for key in rest if with_field else ():
        field += f"[{key}]" if isinstance(key, int) else (f".{key}" if field else str(key))
    return ", ".join(prefix) + (": " if prefix and field else "") + field


def _get(data: Any, path: DataPath) -> Any:
    for key in path:
        if isinstance(data, dict) and key in data:
            data = data[key]
        elif isinstance(data, list) and isinstance(key, int) and 0 <= key < len(data):
            data = data[key]
        else:
            return None
    return data


def _data_path(loc: Sequence[str | int], data: Any) -> tuple[DataPath, str | int | None]:
    """Map a pydantic ``loc`` onto the file data.

    Drops entries that pydantic adds for unions (``'box'``, ``'float'``,
    ``'function-before[...]'``). Returns the path that exists in the data and
    the first entry that does not (a missing field or tuple item), if any.
    """
    path: list[str | int] = []
    node = data
    for i, key in enumerate(loc):
        if isinstance(node, dict) and key in node:
            node = node[key]
            path.append(key)
        elif isinstance(node, list) and isinstance(key, int) and 0 <= key < len(node):
            node = node[key]
            path.append(key)
        elif i == len(loc) - 1 and isinstance(node, dict | list):
            return tuple(path), key
    return tuple(path), None


def _unwrap(tp: Any, node: Any) -> Any:
    while True:
        origin = typing.get_origin(tp)
        if origin is typing.Annotated:
            tp = typing.get_args(tp)[0]
        elif origin is typing.Union or origin is types.UnionType:
            options = [a for a in typing.get_args(tp) if a is not type(None)]
            if len(options) == 1:
                tp = options[0]
                continue
            if isinstance(node, dict):  # discriminated shapes
                for option in options:
                    shape = getattr(option, "model_fields", {}).get("shape")
                    if shape and typing.get_args(shape.annotation) == (node.get("shape"),):
                        return option
            return None
        else:
            return tp


def _model_fields_at(path: DataPath, data: Any) -> list[str]:
    """Field names allowed at ``path`` (for 'did you mean' on unknown fields)."""
    tp: Any = s.RobotFile
    node = data
    for key in path:
        tp = _unwrap(tp, node)
        if isinstance(tp, type) and issubclass(tp, BaseModel):
            fields = {f.alias or k: f for k, f in tp.model_fields.items()}
            if key not in fields:
                return []
            tp = fields[key].annotation
        else:
            args = typing.get_args(tp)
            if not args:
                return []
            tp = args[-1]  # list[X], dict[K, X], tuple[X, ...]
        node = _get(node, (key,))
    tp = _unwrap(tp, node)
    if isinstance(tp, type) and issubclass(tp, BaseModel):
        return [f.alias or k for k, f in tp.model_fields.items()]
    return []


def _schema_problems(exc: ValidationError, doc: YamlDocument, filename: str) -> list[Problem]:
    seen: set[DataPath] = set()
    problems: list[Problem] = []
    for err in exc.errors(include_url=False):
        path, missing = _data_path(err["loc"], doc.data)
        key = (*path, missing) if missing is not None else path
        if key in seen:  # a union reports one error per option; keep the first
            continue
        seen.add(key)
        message = _schema_message(err, path, missing, doc.data)
        problems.append(Problem(filename, doc.line_of(path), _locate(path, doc.data, message)))
    return sorted(problems, key=lambda p: p.line)


def _schema_message(err: Any, path: DataPath, missing: Any, data: Any) -> str:
    kind = err["type"]
    value = err.get("input")
    ctx = err.get("ctx") or {}
    if kind == "missing":
        if isinstance(missing, int):
            return f"too few values: item {missing + 1} is missing"
        return f"missing required field '{missing}'"
    if kind == "extra_forbidden":
        field = path[-1]
        allowed = _model_fields_at(path[:-1], data)
        hint = did_you_mean(field, allowed) or (
            f" (allowed here: {', '.join(allowed)})" if allowed else ""
        )
        return f"unknown field '{field}'{hint}"
    if kind == "union_tag_invalid":
        tags = re.findall(r"'([^']+)'", str(ctx.get("expected_tags", "")))
        return f"unknown shape {ctx.get('tag')!r}; use one of: {', '.join(tags)}" + did_you_mean(
            ctx.get("tag"), tags
        )
    if kind == "union_tag_not_found":
        return "missing 'shape' (box, cylinder, sphere, hull, mesh, capsule or part)"
    if kind == "literal_error":
        options = re.findall(r"'([^']+)'", str(ctx.get("expected", "")))
        listed = ", ".join(options) if options else ctx.get("expected", "")
        return f"{value!r} is not allowed here; use one of: {listed}" + did_you_mean(value, options)
    if kind == "value_error":
        return str(err["msg"]).removeprefix("Value error, ")
    if kind == "string_pattern_mismatch":
        if ctx.get("pattern") == s.NAME_PATTERN:
            return f"{value!r} is not a valid name: use snake_case, like 'upper_arm'"
        return f"{value!r} has the wrong format (expected pattern {ctx.get('pattern')})"
    if kind == "too_short" and isinstance(value, list | dict):
        return f"needs at least {ctx.get('min_length')} item(s), has {len(value)}"
    if kind == "too_long" and isinstance(value, list | dict):
        return f"has {len(value)} values, at most {ctx.get('max_length')} allowed"
    if kind == "model_type" or kind == "dict_type":
        return f"expected a block of fields, got {value!r}"
    msg = str(err["msg"])
    msg = msg[0].lower() + msg[1:] if msg else kind
    return f"{msg}, got {value!r}"


# --------------------------------------------------------------------------
# Building the SI model and checking what the schema cannot
# --------------------------------------------------------------------------
def _show(value: float, joint_type: str) -> str:
    if joint_type == "prismatic":
        return f"{value * 1000:g}mm"
    return f"{math.degrees(value):g}deg"


DEFAULT_SWEEP_STEPS = 5
"""Self-test sweep values for a joint that ``collision.sweep`` doesn't list."""


def _sweep_steps(joint: m.Joint, n: int) -> tuple[float, ...]:
    """``n`` evenly spaced values over the joint's range, ends included.

    A continuous joint wraps around, so its values are spaced over one turn
    without repeating -π at +π.
    """
    if joint.type == "continuous":
        return tuple(-math.pi + 2 * math.pi * i / n for i in range(n))
    lo, hi = joint.limits.lower, joint.limits.upper
    if lo is None or hi is None:  # already reported as a problem
        return (0.0,)
    return tuple(lo + (hi - lo) * i / (n - 1) for i in range(n))


def _not_moving(name: str, joints: tuple[m.Joint, ...], moving: dict[str, m.Joint]) -> str:
    """Why ``name`` has no value of its own in the joint vector, in plain words."""
    joint = next((j for j in joints if j.name == name), None)
    if joint is not None and joint.mimic is not None:
        return f"follows '{joint.mimic.joint}', so its value comes from there"
    if joint is not None:
        return "is fixed, so it has no value"
    return "is not a moving joint" + did_you_mean(name, moving)


class _Builder:
    def __init__(self, parsed: s.RobotFile, doc: YamlDocument, filename: str) -> None:
        self.f = parsed
        self.doc = doc
        self.filename = filename
        self.problems: list[Problem] = []
        self.warnings: list[str] = []
        # The D-H row of the joint that moves each link: the next row starts from it
        self.dh_rows = {
            j.child: m.DhRow(j.dh.theta, j.dh.d, j.dh.a, j.dh.alpha)
            for j in parsed.joints
            if j.dh is not None
        }

    def error(self, path: DataPath, message: str) -> None:
        text = _locate(path, self.doc.data, message)
        self.problems.append(Problem(self.filename, self.doc.line_of(path), text))

    def quantity(self, value: Any, kind: Kind, path: DataPath) -> float | None:
        try:
            return parse_quantity(value, kind)
        except ValueError as exc:
            self.error(path, str(exc))
            return None

    # ----- top level -----
    def build(self, expected_name: str | None) -> m.RobotModel:
        f = self.f
        if expected_name is not None and f.name != expected_name:
            self.error(
                ("name",),
                f"name '{f.name}' must match the file name '{expected_name}.yaml'"
                f" (rename the file or set name: {expected_name})",
            )
        link_names = self.unique([link.name for link in f.links], "links", "link")
        self.unique([j.name for j in f.joints], "joints", "joint")
        self.unique([e.name for e in f.end_effectors], "end_effectors", "end effector")

        self.version_fields()
        links = tuple(self.link(i, link) for i, link in enumerate(f.links))
        joints = tuple(self.joint(i, j, link_names) for i, j in enumerate(f.joints))
        self.tree(link_names)
        self.mimics(joints)
        end_effectors = tuple(
            self.end_effector(i, e, link_names) for i, e in enumerate(f.end_effectors)
        )
        home = self.home(joints)
        ik = self.ik()
        collision = self.collision(link_names, joints)
        display = self.display()
        return m.RobotModel(
            name=f.name,
            title=f.title or f.name.replace("_", " ").title(),
            description=f.description,
            base_link=f.base_link,
            materials={
                k: m.Material(v.color.lower(), v.metalness, v.roughness)
                for k, v in f.materials.items()
            },
            links=links,
            joints=joints,
            end_effectors=end_effectors,
            home=home,
            ik=ik,
            collision=collision,
            display=display,
            mount=self.mount(),
            builder=f.builder.model_dump() if f.builder is not None else None,
            schema=f.schema_,
            source=self.filename,
            warnings=tuple(self.warnings),
        )

    def version_fields(self) -> None:
        """A 0.1 file may not use the 0.2 fields (ADR-0024): name each one used."""
        f = self.f
        if f.schema_ != s.SCHEMA_ID:
            return
        used: list[tuple[DataPath, str]] = []
        if f.mount is not None:
            used.append((("mount",), "mount"))
        if f.builder is not None:
            used.append((("builder",), "builder"))
        for i, link in enumerate(f.links):
            for section in ("visuals", "collisions"):
                for k, shape in enumerate(getattr(link, section)):
                    if shape.shape in ("capsule", "part"):
                        used.append(((("links", i, section, k, "shape")), f"a {shape.shape} shape"))
        for i, j in enumerate(f.joints):
            if j.mimic is not None:
                used.append((("joints", i, "mimic"), "mimic"))
        for i, e in enumerate(f.end_effectors):
            if e.tool is not None:
                used.append((("end_effectors", i, "tool"), "tool"))
        for path, what in used:
            self.error(
                path,
                f"{what} is a robot-description/0.2 feature: change the first line to"
                " 'schema: robot-description/0.2'",
            )

    def mount(self) -> m.Mount:
        mount = self.f.mount
        if mount is None:
            return m.Mount()
        if mount.height < 0:
            self.error(("mount", "height"), "the mount height must be 0 or more (above the floor)")
        elif mount.type == "ceiling" and mount.height == 0:
            self.error(
                ("mount", "height"),
                "a ceiling mount needs a height above the floor, like height: 2m",
            )
        return m.Mount(type=mount.type, height=mount.height)

    def unique(self, names: list[str], section: str, label: str) -> list[str]:
        seen: set[str] = set()
        for i, name in enumerate(names):
            if name in seen:
                self.error((section, i, "name"), f"{label} name '{name}' is used twice")
            seen.add(name)
        return names

    def ref(self, name: str, names: list[str], path: DataPath, what: str, field: str) -> bool:
        if name in names:
            return True
        self.error(path, f"{field} '{name}' is not a {what}{did_you_mean(name, names)}")
        return False

    # ----- links and shapes -----
    def link(self, i: int, link: s.Link) -> m.Link:
        visuals = tuple(
            self.shape(v, ("links", i, "visuals", k)) for k, v in enumerate(link.visuals)
        )
        collisions = tuple(
            self.shape(c, ("links", i, "collisions", k)) for k, c in enumerate(link.collisions)
        )
        if any(v.shape == "mesh" for v in visuals) and not any(
            s.collide for s in (*visuals, *collisions)
        ):
            self.warnings.append(
                f"link '{link.name}' has a mesh but no collision shape: the mesh is only"
                " drawn, so collision checks and the self-test don't see this link."
                " Add a box, cylinder, sphere or hull (collide: true, or under collisions)"
            )
        return m.Link(
            name=link.name,
            visuals=visuals,
            collisions=collisions,
            mass=link.inertial.mass if link.inertial else None,
            com=tuple(link.inertial.com) if link.inertial else None,  # type: ignore[arg-type]
        )

    def shape(self, v: s.Shape, path: DataPath) -> m.Shape:
        if v.material is not None and v.material not in self.f.materials:
            self.error(
                (*path, "material"),
                f"material '{v.material}' is not defined under materials:"
                + did_you_mean(v.material, self.f.materials),
            )
        params: dict[str, Any]

        def positive(field: str, value: float) -> None:
            if value <= 0:
                self.error((*path, field), f"{field} must be greater than 0, got {value}")

        if isinstance(v, s.Box):
            for k, size in enumerate(v.size):
                if size <= 0:
                    self.error((*path, "size", k), f"box sizes must be greater than 0, got {size}")
            params = {"size": tuple(v.size)}
        elif isinstance(v, s.Cylinder):
            positive("length", v.length)
            if v.radius is not None:
                if v.radius_top is not None or v.radius_bottom is not None:
                    self.error(
                        path, "give either radius, or radius_top and radius_bottom, not both"
                    )
                positive("radius", v.radius)
                top = bottom = v.radius
            elif v.radius_top is None or v.radius_bottom is None:
                self.error(path, "missing radius (or radius_top and radius_bottom)")
                top = bottom = 0.0
            else:
                top, bottom = v.radius_top, v.radius_bottom
                if top < 0 or bottom < 0 or max(top, bottom) <= 0:
                    self.error(path, "radius_top and radius_bottom must be >= 0, and one > 0")
            if v.radius_inner < 0 or (v.radius_inner > 0 and v.radius_inner >= min(top, bottom)):
                self.error(
                    (*path, "radius_inner"),
                    "radius_inner must be >= 0 and smaller than the outer radius",
                )
            params = {
                "radius_top": top,
                "radius_bottom": bottom,
                "length": v.length,
                "radius_inner": v.radius_inner,
                "segments": v.segments,
            }
        elif isinstance(v, s.Sphere):
            positive("radius", v.radius)
            params = {"radius": v.radius}
        elif isinstance(v, s.Capsule):
            positive("radius", v.radius)
            if v.length < 0:
                self.error((*path, "length"), f"length must be 0 or more, got {v.length}")
            params = {"radius": v.radius, "length": v.length}
        elif isinstance(v, s.Part):
            if "collisions" in path:
                self.error(
                    (*path, "shape"),
                    "a part is only drawn, so it can't be a collision shape:"
                    " give the link a capsule (or box, cylinder, sphere) here",
                )
            elif "collide" in v.model_fields_set and v.collide:
                self.error(
                    (*path, "collide"),
                    "a part is only drawn (collide: false); give the link a capsule for"
                    " collision checks",
                )
            for key, value in v.params.items():
                numbers = value if isinstance(value, list) else [value]
                if any(
                    isinstance(x, float) and not math.isfinite(x)
                    for x in numbers
                    if not isinstance(x, bool)
                ):
                    self.error((*path, "params", key), f"params.{key} must be a finite number")
            params = {"kind": v.kind, "params": dict(v.params), "finish": v.finish}
        elif isinstance(v, s.Hull):
            for field in ("r1", "r2", "length", "thickness"):
                positive(field, getattr(v, field))
            if v.length <= abs(v.r1 - v.r2):
                self.error(
                    (*path, "length"),
                    f"length ({v.length}) must be greater than |r1 - r2|"
                    f" ({abs(v.r1 - v.r2):.6g}) so the two circles form a plate",
                )
            holes = []
            for k, hole in enumerate(v.holes):
                if hole.radius <= 0:
                    self.error((*path, "holes", k, "radius"), "hole radius must be greater than 0")
                holes.append({"center": tuple(hole.center), "radius": hole.radius})
            params = {
                "r1": v.r1,
                "r2": v.r2,
                "length": v.length,
                "thickness": v.thickness,
                "holes": tuple(holes),
            }
        else:
            params = self.mesh(v, path)
        return m.Shape(
            shape=v.shape,
            params=params,
            origin=self.origin(v.origin),
            name=v.name,
            material=v.material,
            collide=v.collide and v.shape not in ("mesh", "part"),
        )

    def mesh(self, v: s.Mesh, path: DataPath) -> dict[str, Any]:
        """A GLB visual (ADR-0018): a relative ``.glb`` path, drawn only."""
        if "collisions" in path:
            self.error(
                (*path, "shape"),
                "a mesh is only drawn, so it can't be a collision shape:"
                " move it to visuals and give the link a box, cylinder, sphere or hull here",
            )
        elif "collide" in v.model_fields_set and v.collide:
            self.error(
                (*path, "collide"),
                "a mesh is only drawn (collide: false); collision checks use the link's"
                " boxes, cylinders, spheres and hulls",
            )
        uri = v.uri
        parts = uri.split("/")
        if (
            len(parts) < 2
            or parts[0] != "meshes"
            or not uri.lower().endswith(".glb")
            or uri.lower().endswith("/.glb")
            or any(c in uri for c in "\\:%?#")
            or any(part != part.strip() or not part.isprintable() for part in parts)
            or any(part in ("", ".", "..") for part in parts)
        ):
            self.error(
                (*path, "uri"),
                f"uri {uri!r} must be a .glb file in the meshes folder next to the robot"
                " file, written like meshes/upper_arm.glb (no '..', no '/' at the start, no"
                " drive or URL, no %, ? or #, no space at either end of a name); GLB is the"
                " one mesh format supported",
            )
        scale = (v.scale,) * 3 if isinstance(v.scale, int | float) else tuple(v.scale)
        if any(k <= 0 for k in scale):
            self.error((*path, "scale"), f"scale must be greater than 0, got {v.scale}")
        return {"uri": uri, "scale": scale}

    @staticmethod
    def origin(o: s.Origin) -> m.Origin:
        return m.Origin(xyz=tuple(o.xyz), rpy=tuple(o.rpy))  # type: ignore[arg-type]

    # ----- joints -----
    @staticmethod
    def kinds(joint_type: str) -> tuple[Kind, Kind, Kind]:
        if joint_type == "prismatic":
            return Kind.LENGTH, Kind.LINEAR_VELOCITY, Kind.LINEAR_ACCELERATION
        return Kind.ANGLE, Kind.ANGULAR_VELOCITY, Kind.ANGULAR_ACCELERATION

    def joint(self, i: int, j: s.Joint, link_names: list[str]) -> m.Joint:
        path: DataPath = ("joints", i)
        self.ref(j.parent, link_names, (*path, "parent"), "link", "parent")
        self.ref(j.child, link_names, (*path, "child"), "link", "child")
        if j.parent == j.child:
            self.error((*path, "child"), "a joint cannot connect a link to itself")

        position, velocity, acceleration = self.kinds(j.type)
        lim = j.limits or s.Limits()
        lp: DataPath = (*path, "limits")

        def q(value: Any, kind: Kind, field: str) -> float | None:
            return None if value is None else self.quantity(value, kind, (*lp, field))

        lower, upper = q(lim.lower, position, "lower"), q(lim.upper, position, "upper")
        limits = m.Limits(
            lower=lower,
            upper=upper,
            velocity=q(lim.velocity, velocity, "velocity"),
            acceleration=q(lim.acceleration, acceleration, "acceleration"),
        )
        if j.type in ("revolute", "prismatic"):
            if j.mimic is not None and lim.lower is None and lim.upper is None:
                pass  # a follower's range comes from its leader (ADR-0022)
            elif lim.lower is None or lim.upper is None:
                self.error(
                    lp if j.limits else path,
                    f"a {j.type} joint needs limits.lower and limits.upper",
                )
            elif lower is not None and upper is not None and lower > upper:
                self.error(
                    (*lp, "lower"),
                    f"limits.lower ({lim.lower}) > limits.upper ({lim.upper})",
                )
        elif j.type == "continuous" and (lim.lower is not None or lim.upper is not None):
            self.error(lp, "a continuous joint has no lower/upper limits (use revolute)")
        elif j.type == "fixed" and j.limits is not None:
            self.error(lp, "a fixed joint does not move, so it has no limits")
        for field, value in (("velocity", limits.velocity), ("acceleration", limits.acceleration)):
            if value is not None and value <= 0:
                self.error((*lp, field), f"limits.{field} must be greater than 0")

        row = None
        if j.dh is not None:
            row = m.DhRow(j.dh.theta, j.dh.d, j.dh.a, j.dh.alpha)
            origin, axis = self.dh_joint(j, row, path)
        else:
            origin = self.origin(j.origin)
            norm = math.sqrt(sum(a * a for a in j.axis))
            if j.type != "fixed" and norm < 1e-9:
                self.error((*path, "axis"), "axis must not be [0, 0, 0]")
            axis = tuple(a / norm for a in j.axis) if norm >= 1e-9 else (0.0, 0.0, 1.0)

        unit = j.display.unit if j.display else None
        allowed = {"prismatic": ("mm", "m")}.get(j.type, ("deg", "rad"))
        if unit is not None and j.type != "fixed" and unit not in allowed:
            self.error(
                (*path, "display", "unit"),
                f"a {j.type} joint is shown in {' or '.join(allowed)}, not {unit}",
            )

        mimic = None
        if j.mimic is not None:
            mp: DataPath = (*path, "mimic")
            if not math.isfinite(j.mimic.multiplier):
                self.error((*mp, "multiplier"), "multiplier must be a finite number")
            offset = self.quantity(j.mimic.offset, position, (*mp, "offset"))
            mimic = m.Mimic(j.mimic.joint, j.mimic.multiplier, offset or 0.0)
            if j.type == "fixed":
                self.error(mp, "a fixed joint does not move, so it can't follow another joint")
            if j.hardware is not None:
                self.error(
                    (*path, "hardware"),
                    f"'{j.name}' follows '{j.mimic.joint}', so it is never a hardware channel;"
                    f" map '{j.mimic.joint}' instead",
                )

        hardware = None
        if j.hardware is not None:
            hw = j.hardware
            offset = self.quantity(hw.zero_offset, position, (*path, "hardware", "zero_offset"))
            if hw.gear_ratio == 0:
                self.error((*path, "hardware", "gear_ratio"), "gear_ratio must not be 0")
            hardware = m.HardwareMapping(
                hw.device, hw.channel, hw.gear_ratio, hw.direction, offset or 0.0
            )

        return m.Joint(
            name=j.name,
            type=j.type,
            parent=j.parent,
            child=j.child,
            origin=origin,
            axis=axis,  # type: ignore[arg-type]
            limits=limits,
            label=(j.display.label if j.display and j.display.label else j.name),
            display_unit=unit,
            hardware=hardware,
            dh=row,
            mimic=mimic,
        )

    def dh_joint(
        self, j: s.Joint, row: m.DhRow, path: DataPath
    ) -> tuple[m.Origin, tuple[float, float, float]]:
        """A D-H row as the joint's origin and axis (z), from the parent's D-H frame."""
        assert j.dh is not None
        both = [f for f in ("origin", "axis") if f in j.model_fields_set]
        if both:
            self.error(
                (*path, "dh"),
                f"give either dh or {' and '.join(both)}, not both:"
                " the D-H row sets the joint's origin and axis",
            )
        if j.dh.convention == "modified":
            self.error(
                (*path, "dh", "convention"),
                "only the standard (distal) D-H convention is supported, not the modified"
                " (Craig) one: write the row as theta, d about and along z(i-1), then a,"
                " alpha along and about x(i) (ROBOT_DESCRIPTION.md §4a)",
            )
        origin = dh.joint_origin(row, self.dh_rows.get(j.parent))
        return origin, (0.0, 0.0, 1.0)

    def tree(self, link_names: list[str]) -> None:
        f = self.f
        if not self.ref(f.base_link, link_names, ("base_link",), "link", "base_link"):
            return
        parent_of: dict[str, str] = {}
        children: dict[str, list[str]] = {}
        for i, j in enumerate(f.joints):
            if j.child == f.base_link:
                self.error(
                    ("joints", i, "child"),
                    f"'{j.child}' is the base_link, so no joint can move it",
                )
            elif j.child in parent_of:
                self.error(
                    ("joints", i, "child"),
                    f"link '{j.child}' is already the child of another joint"
                    " (every link has exactly one parent joint)",
                )
            else:
                parent_of[j.child] = j.parent
                children.setdefault(j.parent, []).append(j.child)
        if any(j.parent not in link_names or j.child not in link_names for j in f.joints):
            return  # a typo in parent/child is reported already; don't pile on
        reached = {f.base_link}
        todo = [f.base_link]
        while todo:
            for child in children.get(todo.pop(), []):
                if child not in reached:
                    reached.add(child)
                    todo.append(child)
        for i, name in enumerate(link_names):
            if name not in reached:
                why = (
                    "it is part of a closed loop"
                    if name in parent_of
                    else "no joint has it as child"
                )
                self.error(("links", i), f"not connected to base_link '{f.base_link}' ({why})")

    def mimics(self, joints: tuple[m.Joint, ...]) -> None:
        """Each mimic joint follows one joint of the joint vector, of a compatible type,
        and its own limits (if any) hold over the leader's whole range (ADR-0022)."""
        by_name = {j.name: j for j in joints}
        for i, j in enumerate(joints):
            if j.mimic is None or j.type == "fixed":
                continue
            path: DataPath = ("joints", i, "mimic", "joint")
            name = j.mimic.joint
            leader = by_name.get(name)
            if name == j.name:
                self.error(path, f"'{j.name}' can't follow itself")
                continue
            if leader is None:
                self.error(path, f"'{name}' is not a joint{did_you_mean(name, by_name)}")
                continue
            if leader.type == "fixed":
                self.error(path, f"'{name}' is fixed, so there is nothing to follow")
                continue
            if leader.mimic is not None:
                self.error(
                    path,
                    f"'{name}' follows '{leader.mimic.joint}' itself: a mimic joint must follow a"
                    f" joint that moves on its own (make '{j.name}' follow '{leader.mimic.joint}')",
                )
                continue
            if (j.type == "prismatic") != (leader.type == "prismatic"):
                self.error(
                    path,
                    f"'{j.name}' is {j.type} but '{name}' is {leader.type}: a mimic joint"
                    " follows a joint of the same kind (turning or sliding)",
                )
                continue
            self.mimic_range(i, j, leader)

    def mimic_range(self, i: int, j: m.Joint, leader: m.Joint) -> None:
        assert j.mimic is not None
        lo, hi = j.limits.lower, j.limits.upper
        if lo is None and hi is None:
            return
        mult, off = j.mimic.multiplier, j.mimic.offset
        a, b = leader.limits.lower, leader.limits.upper
        if a is None or b is None:  # a continuous leader turns without end
            if mult != 0:
                self.error(
                    ("joints", i, "limits"),
                    f"'{j.name}' has limits but follows the continuous joint"
                    f" '{leader.name}', so it would pass them: remove its limits",
                )
            return
        ends = (mult * a + off, mult * b + off)
        low, high = min(ends), max(ends)
        eps = 1e-9
        if (lo is not None and low < lo - eps) or (hi is not None and high > hi + eps):
            self.error(
                ("joints", i, "limits"),
                f"'{j.name}' follows '{leader.name}' from {_show(low, j.type)} to"
                f" {_show(high, j.type)}, outside its own limits"
                f" ({_show(lo if lo is not None else -math.inf, j.type)} .."
                f" {_show(hi if hi is not None else math.inf, j.type)}):"
                " widen them, or change the multiplier or offset",
            )

    def end_effector(self, i: int, e: s.EndEffector, link_names: list[str]) -> m.EndEffector:
        self.ref(e.parent, link_names, ("end_effectors", i, "parent"), "link", "parent")
        tool = None
        if e.tool is not None:
            if e.tool.length < 0:
                self.error(("end_effectors", i, "tool", "length"), "tool length must be 0 or more")
            tool = m.Tool(type=e.tool.type, length=e.tool.length, grip=e.tool.grip)
        return m.EndEffector(name=e.name, parent=e.parent, origin=self.origin(e.origin), tool=tool)

    def home(self, joints: tuple[m.Joint, ...]) -> tuple[float, ...]:
        moving = {j.name: j for j in joints if j.moves}
        values: dict[str, float] = {}
        for name, raw in self.f.home.items():
            path: DataPath = ("home", name)
            if name not in moving:
                why = _not_moving(name, joints, moving)
                self.error(path, f"home: '{name}' {why}")
                continue
            joint = moving[name]
            value = self.quantity(raw, self.kinds(joint.type)[0], path)
            if value is None:
                continue
            lo, hi = joint.limits.lower, joint.limits.upper
            if lo is not None and hi is not None and not lo - 1e-12 <= value <= hi + 1e-12:
                self.error(
                    path,
                    f"home value {raw} for '{name}' is outside its limits"
                    f" ({_show(lo, joint.type)} .. {_show(hi, joint.type)})",
                )
            values[name] = value
        home = []
        for joint in moving.values():
            if joint.name in values:
                home.append(values[joint.name])
            else:  # 0, or the nearest in-limit value
                lo = joint.limits.lower if joint.limits.lower is not None else -math.inf
                hi = joint.limits.upper if joint.limits.upper is not None else math.inf
                home.append(min(max(0.0, lo), hi))
        return tuple(home)

    # ----- optional blocks -----
    def ik(self) -> m.IkConfig:
        ik = self.f.ik
        for k, c in enumerate(ik.workspace.keepout_cylinders):
            if c.radius <= 0:
                self.error(
                    ("ik", "workspace", "keepout_cylinders", k, "radius"),
                    "radius must be greater than 0",
                )
        return m.IkConfig(
            solver=ik.solver,
            orientation=ik.orientation,
            max_iterations=ik.options.max_iterations,
            damping=ik.options.damping,
            position_tolerance=ik.options.position_tolerance,
            keepout_cylinders=tuple(
                m.KeepoutCylinder(tuple(c.center), c.radius, c.z_max)  # type: ignore[arg-type]
                for c in ik.workspace.keepout_cylinders
            ),
            floor_clearance=ik.workspace.floor_clearance,
        )

    def collision(self, link_names: list[str], joints: tuple[m.Joint, ...]) -> m.CollisionConfig:
        c = self.f.collision
        for k, pair in enumerate(c.ignore_pairs):
            for n, name in enumerate(pair):
                self.ref(name, link_names, ("collision", "ignore_pairs", k, n), "link", "link")
        return m.CollisionConfig(
            ignore_adjacent=c.ignore_adjacent,
            ignore_pairs=tuple(tuple(p) for p in c.ignore_pairs),  # type: ignore[misc]
            floor=c.floor,
            sweep=self.sweep(joints),
        )

    def sweep(self, joints: tuple[m.Joint, ...]) -> tuple[tuple[float, ...], ...]:
        """The self-test sweep values per moving joint; ``DEFAULT_SWEEP_STEPS`` if not listed."""
        moving = {j.name: j for j in joints if j.moves}
        listed: dict[str, tuple[float, ...]] = {}
        for name, spec in self.f.collision.sweep.items():
            path: DataPath = ("collision", "sweep", name)
            if name not in moving:
                why = _not_moving(name, joints, moving)
                self.error(path, f"collision.sweep: '{name}' {why}")
                continue
            joint = moving[name]
            if isinstance(spec, s.SweepSteps):
                listed[name] = _sweep_steps(joint, spec.steps)
                continue
            if not spec:
                self.error(
                    path, f"collision.sweep: give '{name}' at least one value, or {{steps: n}}"
                )
                continue
            values = []
            lo, hi = joint.limits.lower, joint.limits.upper
            for k, raw in enumerate(spec):
                value = self.quantity(raw, self.kinds(joint.type)[0], (*path, k))
                if value is None:
                    continue
                if lo is not None and hi is not None and not lo - 1e-12 <= value <= hi + 1e-12:
                    self.error(
                        (*path, k),
                        f"{raw} is outside the limits of '{name}'"
                        f" ({_show(lo, joint.type)} .. {_show(hi, joint.type)})",
                    )
                values.append(value)
            listed[name] = tuple(values)
        return tuple(
            listed.get(j.name) or _sweep_steps(j, DEFAULT_SWEEP_STEPS) for j in moving.values()
        )

    def display(self) -> m.DisplayConfig:
        d = self.f.display
        target_range = None
        if d.target_range is not None:
            target_range = {}
            for axis in ("x", "y", "z"):
                lo, hi = getattr(d.target_range, axis)
                if lo >= hi:
                    self.error(
                        ("display", "target_range", axis),
                        f"{axis}: the first value must be smaller",
                    )
                target_range[axis] = (lo, hi)
        return m.DisplayConfig(
            target_range=target_range,
            default_target=tuple(d.default_target) if d.default_target else None,  # type: ignore[arg-type]
            paths=self.paths(),
        )

    def paths(self) -> m.DisplayPaths:
        p = self.f.display.paths
        liss = circle = box = None
        if p.lissajous is not None:
            if any(f < 0 for f in p.lissajous.frequency):
                self.error(
                    ("display", "paths", "lissajous", "frequency"),
                    "lissajous frequencies must be 0 or more",
                )
            liss = m.LissajousPath(
                center=tuple(p.lissajous.center),  # type: ignore[arg-type]
                amplitude=tuple(p.lissajous.amplitude),  # type: ignore[arg-type]
                frequency=tuple(p.lissajous.frequency),  # type: ignore[arg-type]
            )
        if p.circle is not None:
            if p.circle.radius <= 0:
                self.error(("display", "paths", "circle", "radius"), "radius must be positive")
            circle = m.CirclePath(center=tuple(p.circle.center), radius=p.circle.radius)  # type: ignore[arg-type]
        if p.box is not None:
            if p.box.z_low >= p.box.z_high:
                self.error(("display", "paths", "box", "z_low"), "z_low must be below z_high")
            box = m.PickAndPlacePath(
                a=tuple(p.box.a),  # type: ignore[arg-type]
                b=tuple(p.box.b),  # type: ignore[arg-type]
                z_high=p.box.z_high,
                z_low=p.box.z_low,
            )
        return m.DisplayPaths(lissajous=liss, circle=circle, box=box)
