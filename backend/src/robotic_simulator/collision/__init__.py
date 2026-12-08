"""Backend interference check: self contacts and the floor (SAFETY.md rule 7).

At one pose (``check``, Phase 2) and along a move (Phase 4): the predicted
motion sampled in time (``trajectory_samples`` and ``first_collision_along``,
what the session checks) or the straight joint-space line
(``first_collision``).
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
    Trajectory,
    first_collision,
    first_collision_along,
    move_time,
    trajectory_samples,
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
    "Trajectory",
    "check",
    "collision_parts",
    "first_collision",
    "first_collision_along",
    "move_time",
    "trajectory_samples",
]
