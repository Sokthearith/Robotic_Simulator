"""Joint-state sources: simulated and hardware (docs/ARCHITECTURE.md §3)."""

from robotic_simulator.joints.hardware import (
    CommandFailure,
    HardwareConfigError,
    HardwareJoints,
    HardwareJointsClosed,
    LimitViolation,
    OutOfLimits,
)
from robotic_simulator.joints.simulated import DEFAULT_VELOCITY, SimulatedJoints, clamp_to_limits
from robotic_simulator.joints.source import JointState, JointStateSource, SourceKind

__all__ = [
    "DEFAULT_VELOCITY",
    "CommandFailure",
    "HardwareConfigError",
    "HardwareJoints",
    "HardwareJointsClosed",
    "JointState",
    "JointStateSource",
    "LimitViolation",
    "OutOfLimits",
    "SimulatedJoints",
    "SourceKind",
    "clamp_to_limits",
]
