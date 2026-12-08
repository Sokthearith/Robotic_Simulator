"""Filters for recordings (Phase 5, P5-T2; ADR-0012).

- ``low_pass(t, y, cutoff_hz)``: a first-order low-pass with its pole
  matched to the analogue filter (``alpha = 1 − exp(−dt/RC)``, per sample, so
  uneven sample times work). ``zero_phase`` runs it forward and backward: no
  delay, twice the attenuation (for recordings, where the whole signal is
  known).
- ``kalman_velocity(t, position, q=…, r=…)``: a constant-velocity Kalman
  filter, position in, (position, velocity) out. ``q`` is the spectral
  density of the acceleration the model allows (units²/s³), ``r`` the
  variance of a position measurement (units²).
- ``r_from_resolution(cpr)``: ``r`` for an encoder with ``cpr`` counts per
  revolution, when quantisation is the only noise.

Pure numpy for the arrays; the recursions run as plain-float loops, which
keeps 30,000 samples well under the 50 ms budget without scipy.
"""

from __future__ import annotations

import math

import numpy as np

from robotic_simulator.analysis.step import as_signal
from robotic_simulator.analysis.types import FloatArray


def _first_order(x: list[float], alpha: list[float], first: float) -> list[float]:
    out = []
    acc = first
    for xi, a in zip(x, alpha, strict=True):
        acc += a * (xi - acc)
        out.append(acc)
    return out


def low_pass(t: object, y: object, cutoff_hz: float, *, zero_phase: bool = True) -> FloatArray:
    """``y`` through a first-order low-pass with its corner at ``cutoff_hz``.

    It starts settled at ``y[0]`` (no start-up transient). With ``zero_phase``
    (the default, for recordings) it runs forward, then backward over the
    result: no phase delay, and the attenuation doubles in dB (a tone at 10×
    the cutoff: about −20 dB once, −40 dB zero-phase).
    """
    tt, yy = as_signal(t, y, min_samples=1)
    cutoff_hz = float(cutoff_hz)
    if not (math.isfinite(cutoff_hz) and cutoff_hz > 0.0):
        raise ValueError(f"the cutoff must be a frequency above 0 Hz, got {cutoff_hz}")
    rc = 1.0 / (2.0 * math.pi * cutoff_hz)
    dt = np.diff(tt)
    # Sample k (k >= 1) moves by alpha_k toward the input; sample 0 is the start.
    alpha = np.concatenate(([0.0], -np.expm1(-dt / rc))).tolist()
    x = yy.tolist()
    out = _first_order(x, alpha, x[0])
    if zero_phase:
        # Backward over the forward result, with the gaps in reverse order.
        back = _first_order(out[::-1], [0.0, *alpha[:0:-1]], out[-1])
        out = back[::-1]
    return np.asarray(out, dtype=np.float64)


_GAIN_SETTLED = 1e-15
"""Relative change of both gains below which they count as converged (even sampling)."""


def _kalman_gains(
    dts: list[float], q: float, r: float, p11: float, *, uniform: bool
) -> tuple[list[float], list[float]]:
    """The gains for each sample after the first. They depend only on the
    sample times, ``q`` and ``r``, not on the data; with ``uniform`` sampling
    they converge, and the converged value is repeated."""
    n = len(dts)
    k0s: list[float] = []
    k1s: list[float] = []
    p00, p01 = r, 0.0
    for dt in dts:
        dt2 = dt * dt
        p00 += dt * (2.0 * p01 + dt * p11) + q * dt2 * dt / 3.0
        p01 += dt * p11 + q * dt2 / 2.0
        p11 += q * dt
        s = p00 + r
        k0 = p00 / s
        k1 = p01 / s
        p11 -= k1 * p01
        p01 -= k0 * p01
        p00 -= k0 * p00
        if (
            uniform
            and k0s
            and abs(k0 - k0s[-1]) <= _GAIN_SETTLED * abs(k0)
            and abs(k1 - k1s[-1]) <= _GAIN_SETTLED * abs(k1)
        ):
            rest = n - len(k0s)
            k0s.extend([k0] * rest)
            k1s.extend([k1] * rest)
            break
        k0s.append(k0)
        k1s.append(k1)
    return k0s, k1s


def kalman_velocity(
    t: object, position: object, *, q: float, r: float
) -> tuple[FloatArray, FloatArray]:
    """Position and velocity from position measurements, by a constant-velocity Kalman filter.

    The state is (position, velocity); between samples ``dt`` apart, the
    velocity drifts by white-noise acceleration of spectral density ``q``
    (process noise ``q·[[dt³/3, dt²/2], [dt²/2, dt]]``), and every sample
    measures the position with variance ``r``. A larger ``q`` follows
    changes faster and smooths less. It starts at the first measurement, at
    rest, with a wide velocity uncertainty. Causal (each output uses only
    the samples up to it).
    """
    tt, z = as_signal(t, position, min_samples=1)
    q = float(q)
    r = float(r)
    if not (math.isfinite(q) and q > 0.0):
        raise ValueError(f"q (the process noise) must be above 0, got {q}")
    if not (math.isfinite(r) and r > 0.0):
        raise ValueError(f"r (the measurement noise) must be above 0, got {r}")
    zs = z.tolist()
    dt_arr = np.diff(tt)
    dts = dt_arr.tolist()
    # A velocity uncertainty wide enough for anything the data can show.
    total = float(tt[-1] - tt[0]) if len(zs) > 1 else 1.0
    span = max(zs) - min(zs)
    p11 = max((span / total) ** 2 * 100.0, r / total**2, 1e-12)
    # Evenly spaced samples: the gains converge, so they stop being computed.
    uniform = len(dts) > 0 and float(np.ptp(dt_arr)) <= 1e-9 * float(dt_arr[0])
    k0s, k1s = _kalman_gains(dts, q, r, p11, uniform=uniform)
    x0, x1 = zs[0], 0.0
    pos_out = [x0]
    vel_out = [x1]
    add_pos = pos_out.append
    add_vel = vel_out.append
    for zk, dt, k0, k1 in zip(zs[1:], dts, k0s, k1s, strict=True):
        x0 += dt * x1  # predict
        innovation = zk - x0
        x0 += k0 * innovation  # update
        x1 += k1 * innovation
        add_pos(x0)
        add_vel(x1)
    return np.asarray(pos_out, dtype=np.float64), np.asarray(vel_out, dtype=np.float64)


def r_from_resolution(cpr: float) -> float:
    """The measurement variance of an encoder with ``cpr`` counts per revolution
    when rounding to a count is the only noise: ``(2π / cpr)² / 12`` (rad²).
    Real encoders add noise; ``r`` a few times larger is a safe start.
    """
    cpr = float(cpr)
    if not (math.isfinite(cpr) and cpr > 0.0):
        raise ValueError(f"the counts per revolution must be above 0, got {cpr}")
    step = 2.0 * math.pi / cpr
    return step * step / 12.0


__all__ = ["kalman_velocity", "low_pass", "r_from_resolution"]
