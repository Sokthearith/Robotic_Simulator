"""System identification (P5-T3, ADR-0012): fit a plant model to a recording.

Two models, both from an input ``u`` (the controller output ``out``, or the
commanded velocity) to a measured output ``y``:

- ``"fopdt"``, first order plus dead time, on **velocity**:
  ``K / (τs + 1) · e^(−θs)``. Parameters ``K``, ``tau`` (s), ``theta`` (s).
- ``"dc_motor"``, the DC motor seen from its position: ``K / (s (τs + 1))``.
  ``K`` is the steady velocity per unit of input. Parameters ``K``, ``tau``.

**How.** The input is held between samples (zero-order hold, as a digital
controller does), so the exact discretised model is ARX-shaped:
``y[k+1] = a·y[k] + K(1 − a)·u[k − d]`` with ``a = e^(−Δt/τ)`` and ``θ = d·Δt``.

1. A linear least-squares fit of that ARX form gives a first estimate of ``τ``.
2. The fit is then refined on the **simulated** output (output error). ARX on
   its own is biased once the measured output is noisy, since the noise
   enters its regressors. For a given ``τ``, the model output is linear in
   ``K`` and an offset, and every delay ``d`` is scored at once by an FFT
   cross-correlation. So the search is one-dimensional, over ``log τ``: a
   coarse grid, then golden-section searches, on block-averaged copies of the
   data (at most τ/5, then τ/20, per block: by the ARX τ, then by the coarse
   stage's); the full data is scored once, at
   the end, for the delay and ``K``. 30,000 samples take a few tens of ms.

The data may start anywhere, but in steady state: at rest for ``dc_motor``
(an initial velocity is fitted too), steady at ``u[0]`` for ``fopdt``.
Unevenly spaced samples are resampled onto their median spacing. Pure:
numpy in, a ``ModelFit`` out.
"""

from __future__ import annotations

import math
from collections.abc import Callable

import numpy as np

from robotic_simulator.analysis.types import FloatArray, ModelFit, ModelKind, Series

MIN_SAMPLES = 20
"""Fewer samples than this is refused as too short."""
MAX_DELAY_FRACTION = 0.5
INPUT_RESOLUTION = 1e-12
"""An input that changes by less than this (relative to its size, at least 1) is flat."""
KEEP_AFTER_CHANGE = 0.25
"""FOPDT: a delay must leave at least this share of the samples after the input's
first change, so the delayed response still overlaps the data it is scored on."""
"""The dead time is searched up to this fraction of the recording."""
# The search over log τ, in two stages on block-averaged data: (samples at
# most, blocks at most this fraction of τ, golden-section tolerance). The
# coarse stage's blocks follow the ARX τ, the fine stage's the coarse τ.
_COARSE = (2000, 0.2, 1e-2)  # after a grid over the whole range
_FINE = (8000, 0.05, 5e-3)  # within ±10 % of the coarse τ
_GRID = 16
_FINE_BRACKET = 0.1
_INV_PHI = (math.sqrt(5.0) - 1.0) / 2.0


def fit_model(
    t: FloatArray,
    u: FloatArray,
    y: FloatArray,
    model: ModelKind,
    *,
    y_unit: str = "",
    u_unit: str = "1",
) -> ModelFit:
    """Fit ``model`` to the input ``u`` and output ``y`` sampled at times ``t`` (s).

    ``y_unit`` and ``u_unit`` only label the result (``K``'s unit and the
    response's). Raises ``ValueError`` with a plain reason for data that can't
    give a model: too short, an input or output that doesn't change, times
    that don't increase, non-finite values. A fit with ``r2`` near 0 found
    no model in the data (e.g. an output that is only noise): show R² with
    the parameters."""
    t, u, y = _checked(t, u, y)
    grid, dt = _uniform_time(t)
    ug = np.interp(grid, t, u)
    yg = np.interp(grid, t, y)

    if model == "fopdt":
        params, simulated = _fit_fopdt(ug, yg, dt)
        units = {"K": _per(y_unit, u_unit), "tau": "s", "theta": "s"}
    elif model == "dc_motor":
        params, simulated = _fit_dc_motor(ug, yg, dt)
        units = {"K": _per(f"{y_unit}/s" if y_unit else "1/s", u_unit), "tau": "s"}
    else:
        raise ValueError(f"unknown model {model!r}: use 'fopdt' or 'dc_motor'")

    response = np.interp(t, grid, simulated)
    return ModelFit(
        model=model,
        params=params,
        units=units,
        r2=_r2(y, response),
        response=Series(name="model", t=t, y=response, unit=y_unit),
    )


# ---------------------------------------------------------------------------
# Checks and the time base
# ---------------------------------------------------------------------------
def _checked(t: FloatArray, u: FloatArray, y: FloatArray) -> tuple[FloatArray, ...]:
    t, u, y = (np.asarray(a, dtype=float).ravel() for a in (t, u, y))
    if not (len(t) == len(u) == len(y)):
        raise ValueError(f"t, u and y must have the same length ({len(t)}, {len(u)}, {len(y)})")
    if len(t) < MIN_SAMPLES:
        raise ValueError(
            f"too short: {len(t)} samples; a model needs at least {MIN_SAMPLES}. "
            "Record for longer, or at a higher telemetry rate"
        )
    if not (np.all(np.isfinite(t)) and np.all(np.isfinite(u)) and np.all(np.isfinite(y))):
        raise ValueError("the data has missing or non-finite values")
    if np.any(np.diff(t) <= 0):
        raise ValueError("the times must increase from one sample to the next")
    if np.ptp(u) <= INPUT_RESOLUTION * max(1.0, float(np.max(np.abs(u)))):
        raise ValueError(
            "the input doesn't change: a model needs a step or another change in the input"
        )
    if np.ptp(y) == 0:
        raise ValueError("the output doesn't change: the joint didn't respond to the input")
    return t, u, y


def _uniform_time(t: FloatArray) -> tuple[FloatArray, float]:
    steps = np.diff(t)
    dt = float(np.median(steps))
    if np.max(np.abs(steps - dt)) <= 1e-6 * dt:
        return t, dt
    count = int(math.floor((t[-1] - t[0]) / dt + 1e-9)) + 1
    return t[0] + dt * np.arange(count), dt


def _per(y_unit: str, u_unit: str) -> str:
    return f"{y_unit or '1'} per {u_unit or '1'}"


def _r2(y: FloatArray, fitted: FloatArray) -> float:
    total = float(np.sum((y - np.mean(y)) ** 2))
    return 1.0 - float(np.sum((y - fitted) ** 2)) / total


# ---------------------------------------------------------------------------
# The first-order lag, in the frequency domain
# ---------------------------------------------------------------------------
class _Lag:
    """``x[k+1] = a·x[k] + (1 − a)·u[k]``, ``x[0] = 0``, for any ``a``: one
    inverse FFT each, with the filter's response written out (no FFT of it).
    With ``y``, also the correlation of ``x`` with ``y`` at every delay."""

    def __init__(self, u: FloatArray, y: FloatArray | None = None) -> None:
        self.n = len(u)
        # x's convolution tail reaches index 2n − 2; the correlation shifts it
        # by up to n − 1 more, so 3n − 2 points keep it from wrapping into y.
        self.size = _fast_size(2 * self.n - 1 if y is None else 3 * self.n - 2)
        self.U = np.fft.rfft(u, self.size)
        changed = np.flatnonzero(u)
        self.first = int(changed[0]) if len(changed) else self.n
        """The first sample where ``u`` isn't 0: ``x`` is 0 before it."""
        self.Y = None if y is None else np.fft.rfft(y, self.size)
        self.s_y = 0.0 if y is None else float(np.sum(y))
        self.s_yy = 0.0 if y is None else float(np.sum(y * y))
        angle = -2.0 * np.pi * np.arange(self.size // 2 + 1) / self.size
        self.w = np.exp(1j * angle)
        self.w_n = np.exp(1j * ((self.n - 1) * angle % (2.0 * np.pi)))  # w^(n−1)

    def response(self, a: float) -> np.ndarray:
        """The spectrum of ``x``: ``h[0] = 0``, ``h[k] = (1 − a)·a^(k−1)`` for 1 ≤ k < n."""
        return (1.0 - a) * self.w * (1.0 - a ** (self.n - 1) * self.w_n) / (1.0 - a * self.w)

    def output(self, X: np.ndarray) -> FloatArray:
        return np.fft.irfft(X, self.size)[: self.n]

    def correlation(self, X: np.ndarray) -> FloatArray:
        """``c[d] = Σ_j x[j]·y[j + d]`` for d = 0 … n − 1."""
        assert self.Y is not None
        return np.fft.irfft(np.conj(X) * self.Y, self.size)[: self.n]


def _fast_size(minimum: int) -> int:
    """The smallest 2^i·3^j·5^k ≥ ``minimum``: sizes the FFT handles fastest."""
    best = 1 << max(minimum - 1, 0).bit_length()
    p5 = 1
    while p5 < best:
        p35 = p5
        while p35 < best:
            size = p35
            while size < minimum:
                size *= 2
            best = min(best, size)
            p35 *= 3
        p5 *= 5
    return best


def _a(tau: float, dt: float) -> float:
    return math.exp(-dt / tau)


def _search(
    cost_at: Callable[[tuple[int, float, float], float | None], Callable[[float], float]],
    tau_guess: float | None,
    lo: float,
    hi: float,
) -> float:
    """The ``log τ`` in [lo, hi] with the lowest cost. ``cost_at(stage, τ)``
    gives the cost on the data decimated for that stage and τ. Coarse: a grid,
    then golden section around its best point; fine: golden section close to
    that. The full data is only scored once, at the end, by the caller."""
    coarse = cost_at(_COARSE, tau_guess)
    grid = np.linspace(lo, hi, _GRID)
    best = int(np.argmin([coarse(g) for g in grid]))
    near = _golden(coarse, grid[max(best - 1, 0)], grid[min(best + 1, _GRID - 1)], _COARSE[2])
    fine = cost_at(_FINE, math.exp(near))
    return _golden(fine, near - _FINE_BRACKET, near + _FINE_BRACKET, _FINE[2])


def _golden(cost: Callable[[float], float], a: float, b: float, tolerance: float) -> float:
    c, d = b - _INV_PHI * (b - a), a + _INV_PHI * (b - a)
    fc, fd = cost(c), cost(d)
    while b - a > tolerance:
        if fc < fd:
            b, d, fd = d, c, fc
            c = b - _INV_PHI * (b - a)
            fc = cost(c)
        else:
            a, c, fc = c, d, fd
            d = a + _INV_PHI * (b - a)
            fd = cost(d)
    return c if fc < fd else d


def _decimated(
    stage: tuple[int, float, float], dt: float, tau_guess: float | None, *arrays: FloatArray
) -> tuple[float, list[FloatArray]]:
    """Block averages down to the stage's sample count, and their spacing; the
    blocks no longer than the stage's fraction of ``τ`` when there is a guess."""
    samples, per_tau, _ = stage
    q = max(1, -(-len(arrays[0]) // samples))
    if tau_guess is not None:
        q = max(1, min(q, int(per_tau * tau_guess / dt)))
    if q == 1:
        return dt, list(arrays)
    m = len(arrays[0]) // q
    return dt * q, [a[: m * q].reshape(m, q).mean(axis=1) for a in arrays]


def _tau_bounds(dt: float, n: int, first_guess: float | None) -> tuple[float, float]:
    lo, hi = math.log(dt / 4.0), math.log(4.0 * n * dt)
    if first_guess is not None and lo < math.log(first_guess) < hi:
        # Two decades either side of the ARX estimate, inside the overall range.
        guess = math.log(first_guess)
        lo, hi = max(lo, guess - math.log(100.0)), min(hi, guess + math.log(100.0))
    return lo, hi


# ---------------------------------------------------------------------------
# First order plus dead time
# ---------------------------------------------------------------------------
def _fit_fopdt(u: FloatArray, y: FloatArray, dt: float) -> tuple[dict[str, float], FloatArray]:
    n = len(u)
    du = u - u[0]  # steady at u[0] before the recording
    y_mean = float(np.mean(y))
    y = y - y_mean  # centred, so the error sums don't cancel a large offset
    guess = _arx_tau(du, y, dt)

    def cost_at(stage: tuple[int, float, float], tau: float | None) -> Callable[[float], float]:
        stage_dt, (stage_u, stage_y) = _decimated(stage, dt, tau, du, y)
        score = _fopdt_scorer(_Lag(stage_u, stage_y), stage_dt)
        return lambda log_tau: score(log_tau)[0]

    lo, hi = _tau_bounds(dt, n, guess)
    log_tau = _search(cost_at, guess, lo, hi)
    lag = _Lag(du, y)
    _, delay, gain, offset, x = _fopdt_scorer(lag, dt)(log_tau)
    tau = math.exp(log_tau)
    simulated = y_mean + offset + gain * np.concatenate([np.zeros(delay), x[: n - delay]])
    return {"K": gain, "tau": tau, "theta": delay * dt}, simulated


def _fopdt_scorer(
    lag: _Lag, dt: float
) -> Callable[[float], tuple[float, int, float, float, FloatArray]]:
    """For a ``log τ``: the output error of the best delay, the delay (samples),
    ``K``, the offset, and the lag's output ``x`` (before the delay and ``K``).
    The lag's ``u`` starts at 0 (steady before the recording)."""
    n = lag.n
    # A delay that pushes x's whole response past the end leaves a regressor of
    # FFT round-off, whose "fit" can look perfect: keep part of the response.
    after = n - lag.first
    max_delay = max(1, min(int(n * MAX_DELAY_FRACTION), after - int(after * KEEP_AFTER_CHANGE)))
    s_y, s_yy = lag.s_y, lag.s_yy

    def score(log_tau: float) -> tuple[float, int, float, float, FloatArray]:
        X = lag.response(_a(math.exp(log_tau), dt)) * lag.U
        x = lag.output(X)
        s_xy = lag.correlation(X)[:max_delay]
        # x shifted by d leaves out its last d samples: sums over x[0 .. n-1-d].
        s_xx = _head_sums(x * x, max_delay)
        s_x = _head_sums(x, max_delay)
        det = s_xx * n - s_x * s_x
        # Measured against the whole response (s_xx[0]), not each delay's own
        # sums, which are both tiny when only round-off is left.
        scale = max(float(s_xx[0]), 1e-300)
        ok = (s_xx > 1e-9 * scale) & (det > 1e-12 * scale * n)
        k = np.where(ok, (s_xy * n - s_x * s_y) / np.where(ok, det, 1.0), 0.0)
        c = np.where(ok, (s_xx * s_y - s_x * s_xy) / np.where(ok, det, 1.0), s_y / n)
        error = np.where(ok, s_yy - k * s_xy - c * s_y, np.inf)
        d = int(np.argmin(error))
        return float(error[d]), d, float(k[d]), float(c[d]), x

    return score


def _head_sums(values: FloatArray, count: int) -> FloatArray:
    """``Σ values[0 .. n−1−d]`` for d = 0 … count − 1."""
    totals = np.cumsum(values)
    n = len(values)
    return totals[n - 1 - np.arange(count)]


def _arx_tau(u: FloatArray, y: FloatArray, dt: float) -> float | None:
    """A first ``τ`` from linear least squares on ``y[k+1] = a·y[k] + b·u[k] + c``.

    The dead time is ignored here (the refinement finds it), so this only has
    to land within the two decades the refinement searches."""
    A = np.column_stack([y[:-1], u[:-1], np.ones(len(u) - 1)])
    coef, *_ = np.linalg.lstsq(A, y[1:], rcond=None)
    a = float(coef[0])
    if not 0.0 < a < 1.0:
        return None
    return -dt / math.log(a)


# ---------------------------------------------------------------------------
# DC motor, position output
# ---------------------------------------------------------------------------
def _fit_dc_motor(u: FloatArray, y: FloatArray, dt: float) -> tuple[dict[str, float], FloatArray]:
    guess = _arx_tau_position(u, y, dt)

    def cost_at(stage: tuple[int, float, float], tau: float | None) -> Callable[[float], float]:
        stage_dt, (stage_u, stage_y) = _decimated(stage, dt, tau, u, y)
        return _dc_motor_model(stage_u, stage_y, stage_dt)[1]

    lo, hi = _tau_bounds(dt, len(u), guess)
    log_tau = _search(cost_at, guess, lo, hi)
    A = _dc_motor_model(u, y, dt)[0](log_tau)
    coef, *_ = np.linalg.lstsq(A, y, rcond=None)
    return {"K": float(coef[1]), "tau": math.exp(log_tau)}, A @ coef


def _dc_motor_model(
    u: FloatArray, y: FloatArray, dt: float
) -> tuple[Callable[[float], FloatArray], Callable[[float], float]]:
    """For a ``log τ``: the regressors, and the least-squares error."""
    n = len(u)
    lag = _Lag(u)
    steps = np.arange(n)

    def regressors(log_tau: float) -> FloatArray:
        """Columns: offset, the response to ``u`` per unit K, the initial velocity's."""
        tau = math.exp(log_tau)
        a = _a(tau, dt)
        velocity = lag.output(lag.response(a) * lag.U)  # per unit K, from rest
        # Exact for an input held over each step: the position gained in a step.
        gained = u * dt + (velocity - u) * tau * (1.0 - a)
        position = np.concatenate([[0.0], np.cumsum(gained[:-1])])
        initial = tau * (1.0 - a**steps)
        return np.column_stack([np.ones(n), position, initial])

    y_mean = float(np.mean(y))
    yc = y - y_mean  # centred: the normal equations lose less to rounding
    total = float(yc @ yc)

    def cost(log_tau: float) -> float:
        """The least-squares error, by the normal equations (3×3)."""
        A = regressors(log_tau)[:, 1:]
        A = A - A.mean(axis=0)  # the offset column, taken out by centring
        gram, moment = A.T @ A, A.T @ yc
        try:
            coef = np.linalg.solve(gram, moment)
        except np.linalg.LinAlgError:
            return math.inf
        return total - float(coef @ moment)

    return regressors, cost


def _arx_tau_position(u: FloatArray, y: FloatArray, dt: float) -> float | None:
    """A first ``τ`` from the velocity (the position's differences), as for FOPDT."""
    velocity = np.diff(y) / dt
    if np.ptp(velocity) == 0:
        return None
    return _arx_tau(u[:-1], velocity, dt)
