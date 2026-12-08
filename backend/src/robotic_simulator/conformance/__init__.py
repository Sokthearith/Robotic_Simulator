"""The device conformance tool (Phase 4, P4-T10): does a device speak protocol v0 right?

``robotic-simulator conformance`` runs the device checks (``checks.py``)
against any device: a board on a serial port, a board on the network, or a
device program such as FakeDevice or the firmware's ``native_device``. By
default (level ``protocol``) it never powers or moves a motor; level
``motion`` needs ``--allow-motion``. See docs/CONFORMANCE.md.
"""

from robotic_simulator.conformance.checks import CHECKS, LEVELS, Check, Context, checks_for, find
from robotic_simulator.conformance.report import CheckResult, Report
from robotic_simulator.conformance.runner import MotionNotAllowed, run, run_check
from robotic_simulator.conformance.targets import (
    MOTION_TYPES,
    MotionGuard,
    MotionRefused,
    SerialTarget,
    SpawnTarget,
    Target,
    TcpTarget,
)

__all__ = [
    "CHECKS",
    "LEVELS",
    "MOTION_TYPES",
    "Check",
    "CheckResult",
    "Context",
    "MotionGuard",
    "MotionNotAllowed",
    "MotionRefused",
    "Report",
    "SerialTarget",
    "SpawnTarget",
    "Target",
    "TcpTarget",
    "checks_for",
    "find",
    "run",
    "run_check",
]
