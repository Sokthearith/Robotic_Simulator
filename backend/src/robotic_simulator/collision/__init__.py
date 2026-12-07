"""Backend interference check: self contacts and the floor (SAFETY.md rule 7).

At one pose (``check``, Phase 2) and along a straight joint-space move
(``first_collision``, Phase 4).
"""

from robotic_simulator.collision.checker import (
    FLOOR,
    CollisionPair,
    CollisionReport,
    Part,
    check,
    collision_parts,
)
from robotic_simulator.collision.path import (
    PRISMATIC_STEP,
    REVOLUTE_STEP,
    PathCollision,
    first_collision,
)
from robotic_simulator.collision.shapes import COLL_TOL, SAMPLE_STEP

__all__ = [
    "COLL_TOL",
    "FLOOR",
    "PRISMATIC_STEP",
    "REVOLUTE_STEP",
    "SAMPLE_STEP",
    "CollisionPair",
    "CollisionReport",
    "Part",
    "PathCollision",
    "check",
    "collision_parts",
    "first_collision",
]
