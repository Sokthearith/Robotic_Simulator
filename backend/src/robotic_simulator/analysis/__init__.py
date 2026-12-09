"""Control analysis: step metrics, tracking error, filters, system identification.

Pure functions on numpy arrays in SI units (ADR-0012: numpy only). Each lives
in its own module, owned by one Phase 5 task; this package re-exports them
by name, loading a module only when its function is first used, so a module
that isn't written yet doesn't break the others. The signatures are final
(P5-T1); the bodies come with P5-T2 and P5-T3::

    # analysis/step.py (P5-T2)
    step_metrics(t, y, target, start, *, band=0.02) -> StepMetrics

    # analysis/tracking.py (P5-T2)
    tracking_error(t, setpoint, position) -> TrackingError

    # analysis/filters.py (P5-T2)
    low_pass(t, y, cutoff_hz, *, zero_phase=True) -> FloatArray
    kalman_velocity(t, position, *, q, r) -> tuple[FloatArray, FloatArray]
        # (position, velocity)
    r_from_resolution(cpr) -> float

    # analysis/sysid.py (P5-T3)
    fit_model(t, u, y, model, *, y_unit="", u_unit="1") -> ModelFit
        # ValueError with a plain reason for data too short or too flat;
        # the units only label the result

Until a module exists, using one of its functions raises
``NotImplementedError`` naming the task that brings it.
"""

from __future__ import annotations

import importlib
from typing import Any

from robotic_simulator.analysis.types import (
    FilterKind,
    FloatArray,
    JointTrace,
    ModelFit,
    ModelKind,
    Recording,
    Series,
    SeriesName,
    StepMetrics,
    TelemetryFieldName,
    TrackingError,
)

_FUNCTIONS: dict[str, tuple[str, str]] = {
    "step_metrics": ("step", "P5-T2"),
    "tracking_error": ("tracking", "P5-T2"),
    "low_pass": ("filters", "P5-T2"),
    "kalman_velocity": ("filters", "P5-T2"),
    "r_from_resolution": ("filters", "P5-T2"),
    "fit_model": ("sysid", "P5-T3"),
    # Phase 7 (P7-T23): the motor lab
    "iae": ("step", "P7-T23"),
    "tuning_hints": ("hints", "P7-T23"),
    "compare_encoders": ("encoders", "P7-T23"),
}

__all__ = [
    "FilterKind",
    "FloatArray",
    "JointTrace",
    "ModelFit",
    "ModelKind",
    "Recording",
    "Series",
    "SeriesName",
    "StepMetrics",
    "TelemetryFieldName",
    "TrackingError",
    *_FUNCTIONS,
]


def __getattr__(name: str) -> Any:
    if name not in _FUNCTIONS:
        raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
    module, task = _FUNCTIONS[name]
    try:
        loaded = importlib.import_module(f"{__name__}.{module}")
    except ModuleNotFoundError as exc:
        if exc.name != f"{__name__}.{module}":
            raise
        raise NotImplementedError(f"analysis.{name} comes with {task}") from None
    return getattr(loaded, name)
