"""The loaded robot: SI units only, defaults filled in, references checked.

Produced by ``robotic_simulator.model.loader.load_robot``. Immutable, so a
model can be shared between sessions. ``to_json()`` is what
``GET /api/robots/{name}`` serves (docs/ROBOT_DESCRIPTION.md §10).
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
from typing import Any, Literal

Vec3 = tuple[float, float, float]
JointType = Literal["revolute", "continuous", "prismatic", "fixed"]


@dataclass(frozen=True)
class Origin:
    xyz: Vec3 = (0.0, 0.0, 0.0)
    rpy: Vec3 = (0.0, 0.0, 0.0)


@dataclass(frozen=True)
class Material:
    color: str
    metalness: float
    roughness: float


@dataclass(frozen=True)
class Shape:
    """One primitive. ``params`` holds the shape fields in SI (see the spec, §3)."""

    shape: Literal["box", "cylinder", "sphere", "hull", "mesh"]
    params: dict[str, Any]
    origin: Origin
    name: str | None = None
    material: str | None = None
    collide: bool = True


@dataclass(frozen=True)
class Link:
    name: str
    visuals: tuple[Shape, ...] = ()
    collisions: tuple[Shape, ...] = ()
    mass: float | None = None
    com: Vec3 | None = None


@dataclass(frozen=True)
class Limits:
    lower: float | None = None
    upper: float | None = None
    velocity: float | None = None
    acceleration: float | None = None


@dataclass(frozen=True)
class HardwareMapping:
    device: str
    channel: int
    gear_ratio: float
    direction: int
    zero_offset: float


@dataclass(frozen=True)
class DhRow:
    """A standard D-H row, SI (ADR-0017). The joint variable adds to ``theta``
    (revolute, continuous) or to ``d`` (prismatic)."""

    theta: float
    d: float
    a: float
    alpha: float


@dataclass(frozen=True)
class Joint:
    name: str
    type: JointType
    parent: str
    child: str
    origin: Origin
    axis: Vec3
    limits: Limits
    label: str
    display_unit: Literal["deg", "rad", "mm", "m"] | None
    hardware: HardwareMapping | None = None
    dh: DhRow | None = None
    """The row the file gave; ``origin`` and ``axis`` are computed from it."""

    @property
    def moves(self) -> bool:
        return self.type != "fixed"


@dataclass(frozen=True)
class EndEffector:
    name: str
    parent: str
    origin: Origin


@dataclass(frozen=True)
class KeepoutCylinder:
    center: tuple[float, float]
    radius: float
    z_max: float


@dataclass(frozen=True)
class IkConfig:
    solver: str = "dls"
    orientation: str = "none"
    max_iterations: int = 80
    damping: float = 0.02
    position_tolerance: float = 5e-5
    keepout_cylinders: tuple[KeepoutCylinder, ...] = ()
    floor_clearance: float | None = None


@dataclass(frozen=True)
class CollisionConfig:
    ignore_adjacent: bool = True
    ignore_pairs: tuple[tuple[str, str], ...] = ()
    floor: bool = True
    sweep: tuple[tuple[float, ...], ...] = ()
    """Joint values the self-test's interference sweep tries: one tuple per
    moving joint, in ``joint_order``, SI. The sweep is their product."""


@dataclass(frozen=True)
class LissajousPath:
    center: Vec3
    amplitude: Vec3
    frequency: tuple[int, int, int]


@dataclass(frozen=True)
class CirclePath:
    center: Vec3
    radius: float


@dataclass(frozen=True)
class PickAndPlacePath:
    a: tuple[float, float]
    b: tuple[float, float]
    z_high: float
    z_low: float


@dataclass(frozen=True)
class DisplayPaths:
    """Demo trajectories (docs/ROBOT_DESCRIPTION.md §8a); ``None`` when not given."""

    lissajous: LissajousPath | None = None
    circle: CirclePath | None = None
    box: PickAndPlacePath | None = None


@dataclass(frozen=True)
class DisplayConfig:
    target_range: dict[str, tuple[float, float]] | None = None
    default_target: Vec3 | None = None
    paths: DisplayPaths = field(default_factory=DisplayPaths)


@dataclass(frozen=True)
class RobotModel:
    name: str
    title: str
    description: str | None
    base_link: str
    materials: dict[str, Material]
    links: tuple[Link, ...]
    joints: tuple[Joint, ...]
    end_effectors: tuple[EndEffector, ...]
    home: tuple[float, ...]
    ik: IkConfig = field(default_factory=IkConfig)
    collision: CollisionConfig = field(default_factory=CollisionConfig)
    display: DisplayConfig = field(default_factory=DisplayConfig)
    source: str | None = None
    """File the model was loaded from (not served)."""
    warnings: tuple[str, ...] = ()
    """What loaded but may surprise, in plain words (not served; the editor shows them)."""

    @property
    def joint_order(self) -> tuple[str, ...]:
        """Names of the moving joints, in file order: the joint vector order."""
        return tuple(j.name for j in self.joints if j.moves)

    @property
    def moving_joints(self) -> tuple[Joint, ...]:
        return tuple(j for j in self.joints if j.moves)

    def link(self, name: str) -> Link:
        return next(link for link in self.links if link.name == name)

    def joint(self, name: str) -> Joint:
        return next(j for j in self.joints if j.name == name)

    def to_json(self) -> dict[str, Any]:
        data = asdict(self)
        data.pop("source")
        data.pop("warnings")
        for joint in data["joints"]:  # served only where the file gives one
            if joint["dh"] is None:
                del joint["dh"]
        return {
            "schema": "robot-description/0.1",
            **data,
            "joint_order": list(self.joint_order),
        }

    def summary(self) -> dict[str, Any]:
        """Entry for ``GET /api/robots``."""
        return {
            "name": self.name,
            "title": self.title,
            "description": self.description,
            "joints": len(self.joint_order),
        }
