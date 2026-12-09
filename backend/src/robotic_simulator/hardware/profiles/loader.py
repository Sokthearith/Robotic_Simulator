"""Load a hardware profile: YAML -> schema check -> SI units -> checked ``HardwareProfile``.

Errors work like the robot loader's (docs/ROBOT_DESCRIPTION.md §11): every
problem names the file, the YAML line and the field, and all problems in a
file are reported together, in line order.

``merge_mapping`` combines a robot file's ``hardware:`` defaults with a
profile (the profile wins) into one ``RobotMapping``.
"""

from __future__ import annotations

import re
import types
import typing
from collections.abc import Sequence
from pathlib import Path
from typing import Any

from pydantic import BaseModel, ValidationError

from robotic_simulator.hardware.mapping import (
    ChannelKey,
    ChannelMapping,
    JointMapping,
    RobotMapping,
)
from robotic_simulator.hardware.profiles import schema as s
from robotic_simulator.hardware.profiles.profile import (
    ChannelConfig,
    DeviceConfig,
    HardwareProfile,
    PidConfig,
    ServoConfig,
    TransportConfig,
)
from robotic_simulator.model.loader import Problem, did_you_mean
from robotic_simulator.model.robot import RobotModel
from robotic_simulator.model.schema import NAME_PATTERN
from robotic_simulator.model.units import EXAMPLES, Kind, parse_quantity
from robotic_simulator.model.yaml_source import Path as DataPath
from robotic_simulator.model.yaml_source import YamlDocument, YamlSyntaxError, parse_yaml


class HardwareProfileError(Exception):
    """A hardware profile could not be loaded or used. ``problems`` lists every issue."""

    def __init__(self, problems: Sequence[Problem]) -> None:
        self.problems = list(problems)
        super().__init__("\n".join(str(p) for p in self.problems))


def load_profile(path: str | Path, model: RobotModel | None = None) -> HardwareProfile:
    """Load ``path``. With ``model``, the profile is also checked against that robot."""
    path = Path(path)
    try:
        text = path.read_text(encoding="utf-8")
    except UnicodeDecodeError as exc:
        raise HardwareProfileError([Problem(str(path), 1, f"not UTF-8 text: {exc}")]) from exc
    return load_profile_text(text, filename=str(path), model=model)


def load_profile_text(
    text: str, filename: str = "<profile>", model: RobotModel | None = None
) -> HardwareProfile:
    try:
        doc = parse_yaml(text)
    except YamlSyntaxError as exc:
        raise HardwareProfileError([Problem(filename, exc.line, exc.message)]) from exc
    if not isinstance(doc.data, dict):
        raise HardwareProfileError(
            [Problem(filename, 1, "a hardware profile must be a YAML mapping (schema:, robot:…)")]
        )
    try:
        parsed = s.ProfileFile.model_validate(doc.data)
    except ValidationError as exc:
        raise HardwareProfileError(_schema_problems(exc, doc, filename)) from exc
    builder = _Builder(parsed, doc, filename)
    profile = builder.build()
    problems = builder.problems
    if model is not None:
        problems += check_against_model(profile, model)
    if problems:
        raise HardwareProfileError(sorted(problems, key=lambda p: p.line))
    return profile


# --------------------------------------------------------------------------
# Checks that need the robot
# --------------------------------------------------------------------------
_NEEDS: dict[str, Kind] = {"prismatic": Kind.LENGTH}


def _a(kind: Kind) -> str:
    return ("an " if kind.value[0] in "aeiou" else "a ") + kind.value


def check_against_model(profile: HardwareProfile, model: RobotModel) -> list[Problem]:
    """Problems using ``profile`` with ``model``: another robot, unknown joints, wrong units."""
    problems: list[Problem] = []

    def error(path: DataPath, message: str) -> None:
        problems.append(Problem(profile.source, profile.line_of(*path), message))

    if profile.robot != model.name:
        error(
            ("robot",),
            f"robot: this profile is for '{profile.robot}', but the robot is '{model.name}'",
        )
    joints = {j.name: j for j in model.moving_joints}
    mimics = {j.name: j.mimic.joint for j in model.mimic_joints if j.mimic is not None}
    for name in (*(c.joint for c in profile.mapping), *profile.unmapped):
        if name in mimics:
            leader = mimics[name]
            error(
                ("mapping", name),
                f"mapping.{name}: '{name}' is a mimic joint: it follows '{leader}' and has"
                f" no motor of its own, so map '{leader}' instead",
            )
            continue
        if name not in joints:
            error(
                ("mapping", name),
                f"mapping.{name}: '{model.name}' has no moving joint '{name}'"
                f"{did_you_mean(name, joints)} (joints: {', '.join(joints)})",
            )
            continue
        given = profile.offset_kinds.get(name)
        needed = _NEEDS.get(joints[name].type, Kind.ANGLE)
        if given is not None and given is not needed:
            error(
                ("mapping", name, "zero_offset"),
                f"mapping.{name}.zero_offset: this is {_a(given)}, but '{name}' is a"
                f" {joints[name].type} joint, so {_a(needed)} is needed,"
                f" like {EXAMPLES[needed]}",
            )
    for name, (lower, upper) in profile.limits.items():
        joint = joints.get(name)
        if joint is None:
            continue  # reported above
        lim = joint.limits
        where = ("mapping", name, "limits")
        if lower is not None and lim.lower is not None and lower < lim.lower:
            error(
                where,
                f"mapping.{name}.limits.lower: {lower:.6g} is below the robot file's"
                f" {lim.lower:.6g}; a profile may only narrow the travel",
            )
        if upper is not None and lim.upper is not None and upper > lim.upper:
            error(
                where,
                f"mapping.{name}.limits.upper: {upper:.6g} is above the robot file's"
                f" {lim.upper:.6g}; a profile may only narrow the travel",
            )
        if lower is not None and upper is not None and lower >= upper:
            error(where, f"mapping.{name}.limits: lower must be less than upper")
    return problems


def merge_mapping(model: RobotModel, profile: HardwareProfile | None = None) -> RobotMapping:
    """The robot's ``hardware:`` defaults, overridden per joint by ``profile``.

    A joint the profile maps takes the profile's entry; a joint the profile
    maps to ``null`` is unmapped; any other joint keeps its robot-file default.
    With a profile, a default must name one of the profile's devices and
    channels. Raises ``HardwareProfileError``.
    """
    problems: list[Problem] = []
    robot_file = model.source or f"{model.name}.yaml"
    defaults: dict[str, ChannelMapping] = {}
    for j in model.moving_joints:
        if j.hardware is None:
            continue
        hw = j.hardware
        try:
            mapping = JointMapping(hw.gear_ratio, hw.direction, hw.zero_offset)  # type: ignore[arg-type]
        except ValueError as exc:
            problems.append(Problem(robot_file, 1, f"joint '{j.name}': hardware: {exc}"))
            continue
        defaults[j.name] = ChannelMapping(j.name, hw.device, hw.channel, mapping)

    chosen: dict[str, tuple[ChannelMapping, bool]] = {
        name: (c, False) for name, c in defaults.items()
    }
    if profile is not None:
        problems += check_against_model(profile, model)
        for name in profile.unmapped:
            chosen.pop(name, None)
        for c in profile.mapping:
            if c.joint in model.joint_order:  # unknown joints: reported above
                chosen[c.joint] = (c, True)
        for name, (c, from_profile) in chosen.items():
            if from_profile:
                continue
            device = profile.device(c.device)
            if device is None or device.channel(c.channel) is None:
                what = (
                    f"device '{c.device}'"
                    if device is None
                    else f"channel {c.channel} of device '{c.device}'"
                )
                problems.append(
                    Problem(
                        profile.source,
                        profile.line_of("mapping"),
                        f"mapping: joint '{name}' keeps its default from {robot_file}, which"
                        f" uses {what}, but this profile doesn't define it. Map '{name}' here,"
                        f" or write '{name}: null' to leave it unmapped",
                    )
                )

    used: dict[ChannelKey, str] = {}
    for name in model.joint_order:
        if name not in chosen:
            continue
        c, from_profile = chosen[name]
        if c.key in used:
            if from_profile and profile is not None:
                file, line = profile.source, profile.line_of("mapping", name)
                who = f"mapping.{name}"
            elif profile is not None:
                file, line = profile.source, profile.line_of("mapping")
                who = f"mapping: joint '{name}' (default from {robot_file})"
            else:
                file, line, who = robot_file, 1, f"joint '{name}': hardware"
            problems.append(
                Problem(
                    file,
                    line,
                    f"{who}: channel {c.channel} of '{c.device}' already drives"
                    f" '{used[c.key]}'; a channel can drive only one joint",
                )
            )
            continue
        used[c.key] = name

    if problems:
        raise HardwareProfileError(sorted(problems, key=lambda p: (p.file, p.line)))
    return RobotMapping(model.joint_order, tuple(c for c, _ in chosen.values()))


# --------------------------------------------------------------------------
# Building the profile and checking what the schema cannot
# --------------------------------------------------------------------------
def _offset(value: float | str) -> tuple[float, Kind | None]:
    """``zero_offset`` without knowing the joint: an angle or a length.

    Returns the SI value and the kind its unit names (``None``: a bare number).
    """
    results: dict[Kind, float] = {}
    for kind in (Kind.ANGLE, Kind.LENGTH):
        try:
            results[kind] = parse_quantity(value, kind)
        except ValueError:
            pass
    if not results:
        raise ValueError(
            f"{value!r} is not an angle or a length; write it like"
            f" {EXAMPLES[Kind.ANGLE]} (a turning joint) or {EXAMPLES[Kind.LENGTH]} (a sliding one)"
        )
    if len(results) == 2:  # a bare number: SI either way
        return results[Kind.ANGLE], None
    ((kind, number),) = results.items()
    return number, kind


class _Builder:
    def __init__(self, parsed: s.ProfileFile, doc: YamlDocument, filename: str) -> None:
        self.f = parsed
        self.doc = doc
        self.filename = filename
        self.problems: list[Problem] = []

    def error(self, path: DataPath, message: str) -> None:
        where = _describe(path, self.doc.data)
        text = f"{where}: {message}" if where else message
        self.problems.append(Problem(self.filename, self.doc.line_of(path), text))

    def build(self) -> HardwareProfile:
        f = self.f
        devices = tuple(self.device(i, d) for i, d in enumerate(f.devices))
        seen: dict[str, int] = {}
        for i, d in enumerate(f.devices):
            if d.name in seen:
                self.error(
                    ("devices", i, "name"),
                    f"another device is already called '{d.name}'"
                    f" (line {self.doc.line_of(('devices', seen[d.name]))})",
                )
            else:
                seen[d.name] = i
        by_name = {d.name: d for d in reversed(devices)}  # the first of a name wins

        mapping: list[ChannelMapping] = []
        unmapped: list[str] = []
        limits: dict[str, tuple[float | None, float | None]] = {}
        offset_kinds: dict[str, Kind | None] = {}
        used: dict[ChannelKey, str] = {}
        for joint, entry in f.mapping.items():
            path: DataPath = ("mapping", joint)
            if entry is None:
                unmapped.append(joint)
                continue
            ok = True
            device = by_name.get(entry.device)
            if device is None:
                self.error(
                    (*path, "device"),
                    f"no device called '{entry.device}'{did_you_mean(entry.device, by_name)}"
                    f" (devices: {', '.join(seen)})",
                )
                ok = False
            elif device.channel(entry.channel) is None:
                chans = ", ".join(str(c.ch) for c in device.channels)
                self.error(
                    (*path, "channel"),
                    f"device '{entry.device}' has no channel {entry.channel} (channels: {chans})",
                )
                ok = False
            key = ChannelKey(entry.device, entry.channel)
            if ok and key in used:
                self.error(
                    (*path, "channel"),
                    f"channel {entry.channel} of '{entry.device}' is already mapped to"
                    f" '{used[key]}'; a channel can drive only one joint",
                )
                ok = False
            if entry.gear_ratio == 0:
                self.error((*path, "gear_ratio"), "gear_ratio can't be 0")
                continue
            try:
                offset, kind = _offset(entry.zero_offset)
            except ValueError as exc:
                self.error((*path, "zero_offset"), str(exc))
                continue
            try:
                jm = JointMapping(entry.gear_ratio, entry.direction, offset)
            except ValueError as exc:
                self.error(path, str(exc))
                continue
            if ok:
                used[key] = joint
                offset_kinds[joint] = kind
                mapping.append(ChannelMapping(joint, entry.device, entry.channel, jm))
            if entry.limits is not None:
                ends: list[float | None] = []
                for end in ("lower", "upper"):
                    value = getattr(entry.limits, end)
                    try:
                        ends.append(None if value is None else _offset(value)[0])
                    except ValueError as exc:
                        self.error((*path, "limits", end), str(exc))
                        ends.append(None)
                if ends != [None, None]:
                    limits[joint] = (ends[0], ends[1])

        return HardwareProfile(
            name=Path(self.filename).stem,
            robot=f.robot,
            devices=devices,
            mapping=tuple(mapping),
            unmapped=tuple(unmapped),
            source=self.filename,
            lines=dict(self.doc.lines),
            offset_kinds=offset_kinds,
            limits=limits,
        )

    def device(self, i: int, d: s.Device) -> DeviceConfig:
        path: DataPath = ("devices", i)
        t = d.transport
        if isinstance(t, s.SerialTransport):
            if t.port == "auto" and t.match_vid_pid is None:
                self.error(
                    (*path, "transport"),
                    'port: auto needs match_vid_pid (like "10C4:EA60") to find the board;'
                    " or give the port, like port: /dev/ttyUSB0",
                )
            transport = TransportConfig("serial", t.port, t.match_vid_pid, t.baud)
        else:
            transport = TransportConfig("fake")
        channels: list[ChannelConfig] = []
        seen: set[int] = set()
        for k, c in enumerate(d.channels):
            if c.ch in seen:
                self.error((*path, "channels", k, "ch"), f"channel {c.ch} is listed twice")
                continue
            seen.add(c.ch)
            pid = PidConfig(c.pid.kp, c.pid.ki, c.pid.kd, c.pid.i_max) if c.pid else None
            servo = None
            if isinstance(c, s.ChannelEntry02) and c.servo is not None:
                where: DataPath = (*path, "channels", k, "servo")
                try:
                    servo = ServoConfig(
                        c.servo.min_us,
                        c.servo.max_us,
                        parse_quantity(c.servo.range, Kind.ANGLE),
                        _offset(c.servo.park)[0],
                    )
                except ValueError as exc:
                    self.error(where, str(exc))
            extra: dict[str, Any] = {}
            if isinstance(c, s.ChannelEntry02):
                extra = {
                    "encoder2": _part(c.encoder2) if c.encoder2 is not None else None,
                    "pid_source": c.pid_source,
                    "servo": servo,
                    "gains": dict(c.gains) if c.gains is not None else None,
                    "calibrated": c.calibrated.model_dump() if c.calibrated else None,
                }
            channels.append(ChannelConfig(c.ch, _part(c.motor), _part(c.encoder), pid, **extra))
        return DeviceConfig(d.name, transport, tuple(channels))


def _part(p: s.Part) -> dict[str, Any]:
    return {"type": p.type, **(p.model_extra or {})}


# --------------------------------------------------------------------------
# Locating problems in the file
# --------------------------------------------------------------------------
def _get(data: Any, path: DataPath) -> Any:
    for key in path:
        if isinstance(data, dict) and key in data:
            data = data[key]
        elif isinstance(data, list) and isinstance(key, int) and 0 <= key < len(data):
            data = data[key]
        else:
            return None
    return data


def _describe(path: DataPath, data: Any) -> str:
    """``("devices", 0, "channels", 1, "motor", "type")`` ->
    ``"device 'arm', channel 1: motor.type"``. Always names the field."""
    prefix: list[str] = []
    rest = list(path)
    if len(rest) >= 2 and rest[0] == "devices" and isinstance(rest[1], int):
        item = _get(data, rest[:2])
        name = item.get("name") if isinstance(item, dict) else None
        prefix.append(f"device '{name}'" if isinstance(name, str) else f"device #{rest[1] + 1}")
        if len(rest) >= 4 and rest[2] == "channels" and isinstance(rest[3], int):
            chan = _get(data, rest[:4])
            ch = chan.get("ch") if isinstance(chan, dict) else None
            prefix.append(
                f"channel {ch}"
                if isinstance(ch, int) and not isinstance(ch, bool)
                else f"channels[{rest[3]}]"
            )
            rest = rest[4:]
        else:
            rest = rest[2:]
    field = ""
    for key in rest:
        field += f"[{key}]" if isinstance(key, int) else (f".{key}" if field else str(key))
    return ", ".join(prefix) + (": " if prefix and field else "") + field


def _data_path(loc: Sequence[str | int], data: Any) -> tuple[DataPath, str | int | None]:
    """Map a pydantic ``loc`` onto the file data (skipping union tags like ``'serial'``).

    Returns the path that exists, and the first entry that doesn't (a missing field).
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


def _model_of(tp: Any, node: Any) -> Any:
    while True:
        origin = typing.get_origin(tp)
        if origin is typing.Annotated:
            tp = typing.get_args(tp)[0]
        elif origin is typing.Union or origin is types.UnionType:
            options = [a for a in typing.get_args(tp) if a is not type(None)]
            if len(options) == 1:
                tp = options[0]
                continue
            if isinstance(node, dict):  # transports, by "type"
                for option in options:
                    tag = getattr(option, "model_fields", {}).get("type")
                    if tag and typing.get_args(tag.annotation) == (node.get("type"),):
                        return option
            return None
        else:
            return tp


def _fields_at(path: DataPath, data: Any) -> list[str]:
    """Field names allowed at ``path`` (for 'did you mean' on unknown fields)."""
    tp: Any = s.ProfileFile
    node = data
    for key in path:
        tp = _model_of(tp, node)
        if isinstance(tp, type) and issubclass(tp, BaseModel):
            fields = {f.alias or k: f for k, f in tp.model_fields.items()}
            if key not in fields:
                return []
            tp = fields[key].annotation
        else:
            args = typing.get_args(tp)
            if not args:
                return []
            tp = args[-1]  # list[X], dict[K, X]
        node = _get(node, (key,))
    tp = _model_of(tp, node)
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
        where = _describe(path, doc.data)
        text = f"{where}: {message}" if where else message
        problems.append(Problem(filename, doc.line_of(path), text))
    return sorted(problems, key=lambda p: p.line)


def _schema_message(err: Any, path: DataPath, missing: Any, data: Any) -> str:
    kind = err["type"]
    value = err.get("input")
    ctx = err.get("ctx") or {}
    if kind == "missing":
        return f"missing required field '{missing}'"
    if kind == "extra_forbidden":
        field = path[-1]
        allowed = _fields_at(path[:-1], data)
        hint = did_you_mean(field, allowed) or (
            f" (allowed here: {', '.join(allowed)})" if allowed else ""
        )
        return f"unknown field{hint}"
    if kind == "union_tag_invalid":
        tags = re.findall(r"'([^']+)'", str(ctx.get("expected_tags", "")))
        return f"unknown type {ctx.get('tag')!r}; use one of: {', '.join(tags)}" + did_you_mean(
            ctx.get("tag"), tags
        )
    if kind == "union_tag_not_found":
        return "missing 'type' (serial or fake)"
    if kind == "literal_error":
        options = re.findall(r"'([^']+)'|(-?\d+)", str(ctx.get("expected", "")))
        listed = ", ".join(a or b for a, b in options) or str(ctx.get("expected", ""))
        return f"{value!r} is not allowed here; use one of: {listed}"
    if kind == "value_error":
        return str(err["msg"]).removeprefix("Value error, ")
    if kind == "string_pattern_mismatch":
        if ctx.get("pattern") == NAME_PATTERN:
            return f"{value!r} is not a valid name: use snake_case, like 'arm_controller'"
        if ctx.get("pattern") == s.VID_PID_PATTERN:
            return f'{value!r} is not a USB VID:PID; write it like "10C4:EA60"'
        return f"{value!r} has the wrong format (expected pattern {ctx.get('pattern')})"
    if kind == "too_short" and isinstance(value, list | dict):
        return f"needs at least {ctx.get('min_length')} item(s), has {len(value)}"
    if kind in ("model_type", "dict_type", "model_attributes_type"):
        return f"expected a block of fields, got {value!r}"
    msg = str(err["msg"])
    msg = msg[0].lower() + msg[1:] if msg else kind
    return f"{msg}, got {value!r}"
