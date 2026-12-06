"""Backend interference check: self contacts and the floor (Phase 2, SAFETY.md rule 7)."""

from robotic_simulator.collision.checker import (
    FLOOR,
    CollisionPair,
    CollisionReport,
    Part,
    check,
    collision_parts,
)
from robotic_simulator.collision.shapes import COLL_TOL, SAMPLE_STEP

__all__ = [
    "COLL_TOL",
    "FLOOR",
    "SAMPLE_STEP",
    "CollisionPair",
    "CollisionReport",
    "Part",
    "check",
    "collision_parts",
]
