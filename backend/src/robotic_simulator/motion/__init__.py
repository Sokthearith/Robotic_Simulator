"""Motion planning in the backend (ADR-0030): profiles, joint and linear
moves, programs as one timeline, and the analysis of the last move.

The session (``session/motion.py``) plans with this package and
``SimulatedJoints.play`` plays the result; nothing here keeps state except
``analysis.LAST`` (the last move's CSV).
"""

from robotic_simulator.motion.analysis import LAST, Analysis, analyse
from robotic_simulator.motion.plan import (
    LinearFailure,
    Plan,
    collision_samples,
    concat,
    hold,
    joint_move,
    linear_move,
    motion_limits,
)
from robotic_simulator.motion.profiles import Shape, duration
from robotic_simulator.motion.program import (
    PlanCollision,
    ProgramError,
    ProgramPlan,
    check_program,
    dump_program,
    first_collision,
    load_program,
    plan_program,
)

__all__ = [
    "LAST",
    "Analysis",
    "LinearFailure",
    "Plan",
    "PlanCollision",
    "ProgramError",
    "ProgramPlan",
    "Shape",
    "analyse",
    "check_program",
    "collision_samples",
    "concat",
    "duration",
    "dump_program",
    "first_collision",
    "hold",
    "joint_move",
    "linear_move",
    "load_program",
    "motion_limits",
    "plan_program",
]
