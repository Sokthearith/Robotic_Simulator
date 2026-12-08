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


def _kalman(
    tt: FloatArray, z: FloatArray, q: float, r: float, p11: float, *, settle: bool
) -> tuple[list[float], list[float]]:
    """The filter itself: covariance, gains and state in one pass of plain floats.

    The gains depend only on the sample times, ``q`` and ``r``, never on the
    data. With ``settle`` (evenly spaced samples) they converge, and once they
    stop changing the rest runs with them held: the same answer, less work.
    """
    dt = np.diff(tt)
    # The process noise of each gap, q·[[dt³/3, dt²/2], [dt²/2, dt]], computed at once.
    q3 = (q * dt**3 / 3.0).tolist()
    q2 = (q * dt**2 / 2.0).tolist()
    q1 = (q * dt).tolist()
    zs = z.tolist()
    x0, x1 = zs[0], 0.0
    pos = [x0]
    vel = [x1]
    add_pos = pos.append
    add_vel = vel.append
    p00, p01 = r, 0.0
    g0 = g1 = 0.0
    k0 = k1 = math.nan
    steps = zip(dt.tolist(), q3, q2, q1, zs[1:], strict=True)
    for d, n3, n2, n1, zk in steps:
        a = p00 + d * (2.0 * p01 + d * p11) + n3  # predict the covariance
        b = p01 + d * p11 + n2
        p11 += n1
        s = a + r
        g0 = a / s
        g1 = b / s
        p00 = g0 * r  # (I - KH) P, simplified: a - a²/s = a·r/s
        p01 = g1 * r
        p11 -= g1 * b
        x0 += d * x1  # predict the state, then correct it
        e = zk - x0
        x0 += g0 * e
        x1 += g1 * e
        add_pos(x0)
        add_vel(x1)
        if (
            settle
            and abs(g0 - k0) <= _GAIN_SETTLED * g0
            and abs(g1 - k1) <= _GAIN_SETTLED * abs(g1)
        ):
            break
        k0, k1 = g0, g1
    for d, _, _, _, zk in steps:  # the same steps, on from the break: the gains held
        x0 += d * x1
        e = zk - x0
        x0 += g0 * e
        x1 += g1 * e
        add_pos(x0)
        add_vel(x1)
    return pos, vel


def kalman_velocity(
    t: object, position: object, *, q: float, r: float
) -> tuple[FloatArray, FloatArray]:
    """Position and velocity from position measurements, by a constant-velocity Kalman filter.

    The state is (position, velocity); between samples ``dt`` apart, the
    velocity drifts by white-noise acceleration of spectral density ``q``
    (process noise ``q·[[dt³/3, dt²/2], [dt²/2, dt]]``), and every sample
    measures the position with variance ``r``. A larger ``q`` follows
    changes faster and smooths less. It starts at the first measurement, at
    rest, with a velocity uncertainty sized from the whole recording (so
    it is for recordings: each output uses the samples up to it, plus that
    one number from the rest).
    """
    tt, z = as_signal(t, position, min_samples=1)
    q = float(q)
    r = float(r)
    if not (math.isfinite(q) and q > 0.0):
        raise ValueError(f"q (the process noise) must be above 0, got {q}")
    if not (math.isfinite(r) and r > 0.0):
        raise ValueError(f"r (the measurement noise) must be above 0, got {r}")
    # A velocity uncertainty wide enough for anything the data can show.
    total = float(tt[-1] - tt[0]) if len(z) > 1 else 1.0
    span = float(np.ptp(z))
    p11 = max((span / total) ** 2 * 100.0, r / total**2, 1e-12)
    dt = np.diff(tt)
    # Evenly spaced samples: the gains converge, so they stop being computed.
    uniform = len(dt) > 0 and float(np.ptp(dt)) <= 1e-9 * float(dt[0])
    pos, vel = _kalman(tt, z, q, r, p11, settle=uniform)
    return np.asarray(pos, dtype=np.float64), np.asarray(vel, dtype=np.float64)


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
