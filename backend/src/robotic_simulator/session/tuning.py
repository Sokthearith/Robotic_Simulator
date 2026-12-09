"""The numbers behind the tuning requests (Phase 5, P5-T6; ADR-0012, ADR-0013).

``session/hardware.py`` handles ``hw.record.*``, ``hw.step``,
``analysis.filter`` and ``analysis.sysid``; this module turns a recording
(``analysis.types.Recording``, joint side, SI units) into what those replies
carry. Pure functions: a recording in, plain values or ``api/schemas`` models
out; ``ValueError`` with a plain reason for data that can't be measured.

- **Series** sent to the browser have at most ``MAX_POINTS`` points
  (``decimate``: evenly spaced samples, the first and the last kept), times
  in s from the recording's first frame, missing values (NaN) left out.
- **Step** (``step_result``): ``analysis.step_metrics`` on ``pos`` against the
  final target, from when the step was asked for; tracking error against the
  device's own setpoint ``pos + err`` after the step (against the final
  target when the device doesn't stream ``err``).
- **Filters** (``filter_series``): ``low_pass`` on any field, ``kalman`` on a
  position (``pos`` or ``target``), with its velocity estimate.
- **System identification** (``model_fit``): the input is the controller
  output ``out``; without it, the setpoint's speed (the derivative of ``pos +
  err``). ``fopdt`` fits ``vel``, ``dc_motor`` fits ``pos``.
"""

from __future__ import annotations

import math
from collections.abc import Mapping

import numpy as np

from robotic_simulator.analysis.filters import kalman_velocity, low_pass, r_from_resolution
from robotic_simulator.analysis.step import iae, step_metrics
from robotic_simulator.analysis.sysid import fit_model
from robotic_simulator.analysis.tracking import tracking_error
from robotic_simulator.analysis.types import FloatArray, JointTrace, ModelKind, Recording
from robotic_simulator.api import schemas as s
from robotic_simulator.hardware.manager import TELEMETRY_FIELDS

MAX_POINTS = 2000
"""The most points of one series sent to the browser (ADR-0012)."""


# ---------------------------------------------------------------------------
# Units, series and recordings as JSON
# ---------------------------------------------------------------------------
def units(length: str) -> dict[str, str]:
    """The unit of each signal of a joint whose positions are in ``length``
    (``rad`` or ``m``)."""
    return {
        "pos": length,
        "pos2": length,
        "target": length,
        "err": length,
        "vel": f"{length}/s",
        "cur": "A",
        "out": "1",
    }


def decimate(t: FloatArray, y: FloatArray, max_points: int = MAX_POINTS) -> tuple[list, list]:
    """``t`` and ``y`` without NaN, thinned to at most ``max_points`` evenly
    spaced samples (the first and the last kept), as lists."""
    keep = np.isfinite(t) & np.isfinite(y)
    t, y = t[keep], y[keep]
    if len(t) > max_points:
        index = np.unique(np.linspace(0, len(t) - 1, max_points).round().astype(int))
        t, y = t[index], y[index]
    return t.tolist(), y.tolist()


def series(name: str, unit: str, t: FloatArray, y: FloatArray, t0: float) -> s.SeriesJson:
    """One signal for the browser: decimated, times from ``t0``."""
    tt, yy = decimate(np.asarray(t, dtype=np.float64) - t0, np.asarray(y, dtype=np.float64))
    return s.SeriesJson(name=name, unit=unit, t=tt, y=yy)


def recording_json(recording: Recording, *, active: bool) -> s.RecordingJson:
    """``hw.recording``'s ``recording``: its joints, fields, length and CSV path."""
    present = {f for trace in recording.joints for f in trace.fields}
    frames = max((len(trace.t) for trace in recording.joints), default=0)
    seconds = max(
        (float(trace.t[-1] - trace.t[0]) for trace in recording.joints if len(trace.t) > 1),
        default=0.0,
    )
    return s.RecordingJson(
        id=recording.id,
        joints=[trace.joint for trace in recording.joints],
        fields=[f for f in TELEMETRY_FIELDS if f in present],
        seconds=seconds,
        frames=frames,
        recording=active,
        csv=csv_path(recording.id),
    )


def csv_path(recording_id: str) -> str:
    return f"/api/recordings/{recording_id}.csv"


def signal(trace: JointTrace, field: str) -> FloatArray:
    """One field of a trace, or ``target`` (``pos + err``). ``ValueError`` if the
    device didn't stream it."""
    if field == "target":
        if "pos" not in trace.fields or "err" not in trace.fields:
            raise ValueError(
                f"'{trace.joint}' has no target in this recording: it needs pos and err, "
                f"and the device streamed {_listed(trace.fields)}"
            )
        return trace.fields["pos"] + trace.fields["err"]
    if field not in trace.fields:
        raise ValueError(
            f"'{trace.joint}' has no {field} in this recording "
            f"(the device streamed {_listed(trace.fields)})"
        )
    return trace.fields[field]  # type: ignore[index]


def _listed(names: Mapping[str, object] | list[str]) -> str:
    return ", ".join(names) or "nothing"


def _finite(t: FloatArray, *ys: FloatArray) -> tuple[FloatArray, ...]:
    keep = np.isfinite(t)
    for y in ys:
        keep &= np.isfinite(y)
    return (t[keep], *(y[keep] for y in ys))


# ---------------------------------------------------------------------------
# hw.step
# ---------------------------------------------------------------------------
def step_result(
    trace: JointTrace, *, target: float, start: float, length: str
) -> tuple[s.StepMetricsJson, s.TrackingErrorJson, list[s.SeriesJson]]:
    """The step's metrics, tracking error and series (``hw.step_result``).

    ``target``: the joint value asked for (rad or m); ``start``: when the step
    was asked for (device clock, s). ``ValueError`` (``step_metrics``'s) when
    there is nothing to measure.
    """
    if "pos" not in trace.fields or len(trace.t) < 2:
        raise ValueError(f"no position telemetry of '{trace.joint}' was recorded")
    t, pos = _finite(trace.t, trace.fields["pos"])
    if len(t) < 2:
        raise ValueError(f"no position telemetry of '{trace.joint}' was recorded")
    start = min(max(start, float(t[0])), float(t[-1]))
    metrics = step_metrics(t, pos, target, start)

    after = t > start
    if "err" in trace.fields:
        tt, p, e = _finite(trace.t, trace.fields["pos"], trace.fields["err"])
        later = tt > start
        tracking = tracking_error(tt[later], p[later] + e[later], p[later])
    else:
        tracking = tracking_error(t[after], np.full(int(after.sum()), target), pos[after])

    unit = units(length)
    t0 = float(trace.t[0])
    if "err" in trace.fields:
        setpoint = trace.fields["pos"] + trace.fields["err"]
    else:  # the step as asked for: the starting value, then the target
        setpoint = np.where(trace.t > start, target, metrics.initial)
    out = [
        series("target", unit["target"], trace.t, setpoint, t0),
        series("pos", unit["pos"], trace.t, trace.fields["pos"], t0),
    ]
    if "err" in trace.fields:
        out.append(series("err", unit["err"], trace.t, trace.fields["err"], t0))
    return (
        s.StepMetricsJson(
            initial=metrics.initial,
            target=metrics.target,
            overshoot=metrics.overshoot,
            steady_state_error=metrics.steady_state_error,
            band=metrics.band,
            rise_time=metrics.rise_time,
            peak_time=metrics.peak_time,
            settling_time=metrics.settling_time,
            iae=iae(t, pos, target, start),
        ),
        s.TrackingErrorJson(
            rms=tracking.rms,
            max_abs=tracking.max_abs,
            mean_abs=tracking.mean_abs,
            samples=tracking.samples,
        ),
        out,
    )


# ---------------------------------------------------------------------------
# analysis.filter
# ---------------------------------------------------------------------------
def filter_series(
    trace: JointTrace,
    field: str,
    kind: str,
    params: Mapping[str, float | bool],
    *,
    length: str,
    resolution_r: float | None = None,
) -> list[s.SeriesJson]:
    """``analysis.series``'s series. ``resolution_r``: the measurement variance
    from the encoder's resolution (joint units²), for ``kalman`` without ``r``;
    ``None`` estimates it from the data."""
    unit = units(length)
    t, y = _finite(trace.t, signal(trace, field))
    if len(t) < 2:
        raise ValueError(f"the recording has fewer than 2 samples of {field} for '{trace.joint}'")
    t0 = float(trace.t[0])
    if kind == "low_pass":
        known = {"cutoff_hz", "zero_phase"}
        _check_params(params, known, required={"cutoff_hz"})
        cutoff = _number(params, "cutoff_hz")
        zero_phase = params.get("zero_phase", True)
        if not isinstance(zero_phase, bool):
            raise ValueError("zero_phase is true or false")
        filtered = low_pass(t, y, cutoff, zero_phase=zero_phase)
        name = f"{field} (low-pass {cutoff:g} Hz{', zero phase' if zero_phase else ''})"
        return [series(name, unit[field], t, filtered, t0)]
    if kind == "kalman":
        if field not in ("pos", "target"):
            raise ValueError(
                f"the Kalman filter estimates a position and its speed: use pos or target, "
                f"not {field}"
            )
        _check_params(params, {"q", "r"}, required={"q"})
        q = _number(params, "q")
        if "r" in params:
            r = _number(params, "r")
        elif resolution_r is not None:
            r = resolution_r
        else:
            r = estimate_r(y)
        p, v = kalman_velocity(t, y, q=q, r=r)
        return [
            series(f"{field} (Kalman)", unit[field], t, p, t0),
            series("vel (Kalman)", unit["vel"], t, v, t0),
        ]
    raise ValueError(f"unknown filter {kind!r}: use low_pass or kalman")


def resolution_r(cpr: float, scale: float) -> float:
    """``r`` (joint units²) for an encoder with ``cpr`` counts per actuator
    revolution behind a mapping of ``scale`` actuator units per joint unit."""
    return r_from_resolution(cpr) / (scale * scale)


def estimate_r(y: FloatArray) -> float:
    """A measurement variance from the data, when the encoder's resolution isn't
    known: for white noise of variance σ² on a smooth signal, the second
    differences have variance 6σ². At least 1e-12, so the filter is defined."""
    if len(y) < 4:
        return 1e-12
    second = np.diff(y, 2)
    return max(float(np.var(second)) / 6.0, 1e-12)


def _check_params(
    params: Mapping[str, float | bool], known: set[str], *, required: set[str]
) -> None:
    unknown = sorted(set(params) - known)
    if unknown:
        raise ValueError(
            f"unknown parameter(s) {', '.join(unknown)}; known: {', '.join(sorted(known))}"
        )
    missing = sorted(required - set(params))
    if missing:
        raise ValueError(f"missing parameter(s): {', '.join(missing)}")


def _number(params: Mapping[str, float | bool], name: str) -> float:
    value = params[name]
    if isinstance(value, bool) or not math.isfinite(float(value)) or float(value) <= 0:
        raise ValueError(f"{name} must be a number above 0, got {value!r}")
    return float(value)


# ---------------------------------------------------------------------------
# analysis.sysid
# ---------------------------------------------------------------------------
def model_fit(
    trace: JointTrace, model: ModelKind, *, length: str
) -> tuple[dict[str, float], dict[str, str], float, list[s.SeriesJson]]:
    """``analysis.model``'s parameters, units, R² and series (the data, then
    the model's response)."""
    unit = units(length)
    output = "vel" if model == "fopdt" else "pos"
    y_all = signal(trace, output)
    if "out" in trace.fields:
        u_all, u_unit = trace.fields["out"], unit["out"]
    elif "pos" in trace.fields and "err" in trace.fields:
        t, sp = _finite(trace.t, trace.fields["pos"] + trace.fields["err"])
        if len(t) < 2:
            raise ValueError(f"the recording of '{trace.joint}' is too short to fit a model")
        u_all = np.interp(trace.t, t, np.gradient(sp, t))
        u_unit = unit["vel"]
    else:
        raise ValueError(
            f"a model needs the input as well as the output: '{trace.joint}' has no "
            "controller output (out) or setpoint (pos and err) in this recording"
        )
    t, u, y = _finite(trace.t, u_all, y_all)
    fit = fit_model(t, u, y, model, y_unit=unit[output], u_unit=u_unit)
    r2 = fit.r2 if math.isfinite(fit.r2) else 0.0
    params = {k: float(v) for k, v in fit.params.items()}
    if not all(math.isfinite(v) for v in params.values()):
        raise ValueError("the fit didn't converge to finite parameters: try a longer recording")
    t0 = float(trace.t[0])
    data = series(output, unit[output], t, y, t0)
    fitted = series("model", unit[output], fit.response.t, fit.response.y, t0)
    return params, dict(fit.units), r2, [data, fitted]


__all__ = [
    "MAX_POINTS",
    "csv_path",
    "decimate",
    "estimate_r",
    "filter_series",
    "model_fit",
    "recording_json",
    "resolution_r",
    "series",
    "signal",
    "step_result",
    "units",
]
