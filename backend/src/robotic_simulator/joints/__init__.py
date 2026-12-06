"""Joint-state sources: simulated now, hardware in Phase 3 (docs/ARCHITECTURE.md §3)."""

from robotic_simulator.joints.simulated import DEFAULT_VELOCITY, SimulatedJoints, clamp_to_limits
from robotic_simulator.joints.source import JointState, JointStateSource, SourceKind

__all__ = [
    "DEFAULT_VELOCITY",
    "JointState",
    "JointStateSource",
    "SimulatedJoints",
    "SourceKind",
    "clamp_to_limits",
]
