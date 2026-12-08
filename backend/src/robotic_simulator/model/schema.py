"""The robot file format ``robot-description/0.1`` as pydantic models.

These models describe the file **as written** (unit strings allowed). The
loader turns a validated file into the SI ``RobotModel``. The JSON Schema in
``docs/schema/robot-description-0.1.json`` is generated from these models by
``python tools/make_robot_schema.py``.

Spec: docs/ROBOT_DESCRIPTION.md.
"""

from __future__ import annotations

import json
from typing import Annotated, Any, Literal

from pydantic import (
    BaseModel,
    BeforeValidator,
    ConfigDict,
    Field,
    WithJsonSchema,
    field_validator,
)

from robotic_simulator.model.units import QUANTITY_PATTERN, Kind, parse_quantity, unit_pattern

SCHEMA_ID = "robot-description/0.1"
NAME_PATTERN = r"^[a-z][a-z0-9_]*$"


def _quantity_type(kind: Kind, description: str) -> Any:
    """A number in SI units, or a string with a unit suffix, converted on validation."""
    return Annotated[
        float,
        BeforeValidator(lambda v: parse_quantity(v, kind)),
        WithJsonSchema(
            {
                "description": description,
                "anyOf": [{"type": "number"}, {"type": "string", "pattern": unit_pattern(kind)}],
            }
        ),
    ]


Length = _quantity_type(Kind.LENGTH, 'Metres, or a string like "150mm" or "30cm"')
Angle = _quantity_type(Kind.ANGLE, 'Radians, or a string like "90deg"')
# A value whose kind depends on the joint type (angle for revolute, length for
# prismatic). Parsed by the loader, which knows the joint type.
JointQuantity = Annotated[
    float | str,
    WithJsonSchema(
        {
            "description": 'SI number (rad or m), or a string like "90deg", "150mm", "180deg/s"',
            "anyOf": [{"type": "number"}, {"type": "string", "pattern": QUANTITY_PATTERN}],
        }
    ),
]
Name = Annotated[str, Field(pattern=NAME_PATTERN, description="snake_case identifier")]
Vec3 = tuple[Length, Length, Length]
Rpy = tuple[Angle, Angle, Angle]
Color = Annotated[str, Field(pattern=r"^#[0-9a-fA-F]{6}$", description='"#rrggbb"')]


class Strict(BaseModel):
    model_config = ConfigDict(extra="forbid")


class Origin(Strict):
    xyz: Vec3 = (0.0, 0.0, 0.0)
    rpy: Rpy = Field(
        default=(0.0, 0.0, 0.0), description="Roll, pitch, yaw about fixed X, Y, Z (as URDF)"
    )


class Material(Strict):
    color: Color
    metalness: float = Field(default=0.0, ge=0.0, le=1.0)
    roughness: float = Field(default=0.5, ge=0.0, le=1.0)


class ShapeBase(Strict):
    name: str | None = Field(default=None, description="Label shown in the UI and in collisions")
    origin: Origin = Origin()
    material: Name | None = None
    collide: bool = Field(default=True, description="Also use this shape for collision checks")


class Box(ShapeBase):
    shape: Literal["box"]
    size: Vec3 = Field(description="x, y, z edge lengths; centred on the origin")


class Cylinder(ShapeBase):
    """Axis along local Z, centred on the origin. Give ``radius`` or both end radii."""

    shape: Literal["cylinder"]
    length: Length
    radius: Length | None = None
    radius_top: Length | None = Field(default=None, description="Radius at the +Z end")
    radius_bottom: Length | None = Field(default=None, description="Radius at the -Z end")
    radius_inner: Length = Field(default=0.0, description="Bore radius of a hollow tube")
    segments: int | None = Field(default=None, ge=3, description="Viewer facets (visual only)")


class Sphere(ShapeBase):
    shape: Literal["sphere"]
    radius: Length


class Hole(Strict):
    center: tuple[Length, Length]
    radius: Length


class Hull(ShapeBase):
    """Rounded plate: circle r1 at the origin, circle r2 at +X·length, extruded along Z."""

    shape: Literal["hull"]
    r1: Length
    r2: Length
    length: Length
    thickness: Length
    holes: list[Hole] = Field(default_factory=list, description="Round through-holes")


class Mesh(ShapeBase):
    """A GLB file, drawn only: collisions use the link's primitives (ADR-0018)."""

    shape: Literal["mesh"]
    uri: str = Field(description="A .glb file, relative to the robot file (no '..')")
    scale: float | tuple[float, float, float] = Field(
        default=1.0, description="One factor, or x, y, z factors"
    )

    @field_validator("scale", mode="before")
    @classmethod
    def _numbers_only(cls, v: Any) -> Any:
        values = v if isinstance(v, list | tuple) else [v]
        if any(isinstance(x, bool) for x in values):
            raise ValueError("scale is a number, or a list of 3 numbers, not true or false")
        return v


Shape = Annotated[Box | Cylinder | Sphere | Hull | Mesh, Field(discriminator="shape")]


class Inertial(Strict):
    mass: float = Field(gt=0)
    com: Vec3 = (0.0, 0.0, 0.0)


class Link(Strict):
    name: Name
    visuals: list[Shape] = Field(default_factory=list)
    collisions: list[Shape] = Field(
        default_factory=list, description="Collision-only shapes (in addition to visuals)"
    )
    inertial: Inertial | None = None


class Limits(Strict):
    lower: JointQuantity | None = None
    upper: JointQuantity | None = None
    velocity: JointQuantity | None = None
    acceleration: JointQuantity | None = None


class JointDisplay(Strict):
    label: str | None = None
    unit: Literal["deg", "rad", "mm", "m"] | None = None


class HardwareMapping(Strict):
    """A joint's default device channel and conversion (ROBOT_DESCRIPTION §7).

    ``hardware/mapping.py`` turns it into a ``JointMapping``; a hardware
    profile may override it (docs/HARDWARE_ABSTRACTION.md §5).
    """

    device: Name
    channel: int = Field(ge=0)
    gear_ratio: float = 1.0
    direction: Literal[1, -1] = 1
    zero_offset: JointQuantity = 0.0


class DhRow(Strict):
    """A standard (distal) Denavit-Hartenberg row (ADR-0017, ROBOT_DESCRIPTION.md §4a)."""

    theta: Angle = Field(description="About z(i-1); the joint angle at q = 0")
    d: Length = Field(description="Along z(i-1); a prismatic joint's travel adds to it")
    a: Length = Field(description="Along x(i)")
    alpha: Angle = Field(description="About x(i)")
    convention: Literal["standard", "modified"] = Field(
        default="standard", description="Only the standard (distal) convention is supported"
    )


class Joint(Strict):
    name: Name
    type: Literal["revolute", "continuous", "prismatic", "fixed"]
    parent: Name
    child: Name
    origin: Origin = Origin()
    axis: tuple[float, float, float] = (0.0, 0.0, 1.0)
    dh: DhRow | None = Field(default=None, description="Instead of origin and axis (§4a)")
    limits: Limits | None = None
    display: JointDisplay | None = None
    hardware: HardwareMapping | None = None


class EndEffector(Strict):
    name: Name
    parent: Name
    origin: Origin = Origin()


class IkOptions(Strict):
    max_iterations: int = Field(default=80, ge=1)
    damping: float = Field(default=0.02, ge=0)
    position_tolerance: Length = 5e-5


class KeepoutCylinder(Strict):
    center: tuple[Length, Length]
    radius: Length
    z_max: Length


class IkWorkspace(Strict):
    keepout_cylinders: list[KeepoutCylinder] = Field(default_factory=list)
    floor_clearance: Length | None = None


class Ik(Strict):
    solver: Literal["dls", "scara_analytic"] = "dls"
    orientation: Literal["none", "tool_down", "full"] = "none"
    options: IkOptions = IkOptions()
    workspace: IkWorkspace = IkWorkspace()


class SweepSteps(Strict):
    steps: int = Field(ge=2, description="Evenly spaced values from limits.lower to limits.upper")


class Collision(Strict):
    ignore_adjacent: bool = Field(
        default=True, description="Skip pairs of links joined directly by a joint"
    )
    ignore_pairs: list[tuple[Name, Name]] = Field(default_factory=list)
    floor: bool = True
    sweep: dict[Name, list[JointQuantity] | SweepSteps] = Field(
        default_factory=dict,
        description=(
            "Joint values the self-test's interference sweep tries, per joint: a list,"
            " or {steps: n}. Joints not listed get 5 steps"
        ),
    )


class TargetRange(Strict):
    x: tuple[Length, Length]
    y: tuple[Length, Length]
    z: tuple[Length, Length]


class LissajousPath(Strict):
    """``p_i = center_i + amplitude_i · sin(frequency_i · t)``, t over one 2π period."""

    center: Vec3
    amplitude: Vec3
    frequency: tuple[int, int, int] = Field(description="Whole numbers, so the path closes")


class CirclePath(Strict):
    """A horizontal circle: ``center + radius · (cos t, -sin t, 0)``."""

    center: Vec3
    radius: Length


class PickAndPlacePath(Strict):
    """Down at ``a``, up, across, down at ``b``, up, back: v4's pick-and-place."""

    a: tuple[Length, Length] = Field(description="x, y of the first spot")
    b: tuple[Length, Length] = Field(description="x, y of the second spot")
    z_high: Length = Field(description="Travel height")
    z_low: Length = Field(description="Pick and place height")


class DisplayPaths(Strict):
    """Demo trajectories for the auto-path buttons and the self-test (Z-up, SI)."""

    lissajous: LissajousPath | None = None
    circle: CirclePath | None = None
    box: PickAndPlacePath | None = Field(default=None, description="Pick and place")


class Display(Strict):
    """UI hints: where the IK target sliders go, and the demo paths."""

    target_range: TargetRange | None = None
    default_target: Vec3 | None = None
    paths: DisplayPaths = DisplayPaths()


class RobotFile(Strict):
    schema_: Literal["robot-description/0.1"] = Field(alias="schema")
    name: Name
    title: str | None = None
    description: str | None = None
    base_link: Name
    materials: dict[Name, Material] = Field(default_factory=dict)
    links: list[Link] = Field(min_length=1)
    joints: list[Joint] = Field(default_factory=list)
    end_effectors: list[EndEffector] = Field(min_length=1)
    ik: Ik = Ik()
    collision: Collision = Collision()
    display: Display = Display()
    home: dict[Name, JointQuantity] = Field(default_factory=dict)

    model_config = ConfigDict(extra="forbid", populate_by_name=True)


def json_schema() -> dict[str, Any]:
    schema = RobotFile.model_json_schema(by_alias=True)
    return {
        **schema,
        "$schema": "https://json-schema.org/draft/2020-12/schema",
        "$id": "https://github.com/Sokthearith/Robotic_Simulator/docs/schema/robot-description-0.1.json",
        "title": "Robot description 0.1",
        "description": "One robot: links, joints, end effectors. See docs/ROBOT_DESCRIPTION.md.",
    }


def json_schema_text() -> str:
    return json.dumps(json_schema(), indent=2) + "\n"
